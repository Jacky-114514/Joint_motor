#!/usr/bin/env python3
"""检查最终 ARM ELF：快环调用闭包在 CCM，数据和栈在普通 SRAM。

示例：python tools/check_ccm.py build/Release/Joint_motor.elf --objdump arm-none-eabi-objdump
仅依赖 Python 标准库和 GNU ARM objdump；不会运行目标固件。
"""

from __future__ import annotations

import argparse
from bisect import bisect_left
from collections import defaultdict, deque
from dataclasses import dataclass
import json
from pathlib import Path
import re
import struct
import subprocess
import sys


CCM = (0x10000000, 0x10008000)
SRAM = (0x20000000, 0x20018000)
FLASH = (0x08000000, 0x08020000)
IRQ_ROOTS = {
    "ADC1_2_IRQHandler": 18,
    "TIM1_UP_TIM16_IRQHandler": 25,
    "ADC3_IRQHandler": 47,
    "TIM7_DAC_IRQHandler": 55,
    "FDCAN1_IT1_IRQHandler": 22,
}
ROOTS = tuple(IRQ_ROOTS) + (
    "Tasks_ControlFastCallback", "ControlFast_AdcError", "ControlFast_Watchdog",
)

# 白名单是项目的回调绑定契约，不代表任意函数指针都可通过检查。
# 每个调用者只允许一个该类间接跳转点；改变绑定或增加调用点时必须重新审阅。
CALLBACKS = {
    "reject_frame": ("ControlFast_AdcError", "ADC.error_callback"),
    "BSP_ADC_IRQHandler": ("Tasks_ControlFastCallback", "ADC.frame_callback"),
    "BSP_TIM7_IRQHandler": ("ControlFast_Watchdog", "System.timeout_callback"),
    "MotorControl_Step": ("BSP_CORDIC_SinCosRad", "Algorithm.sincos_rad"),
    "BSP_FDCAN_PriorityIRQHandler": ("receive_stop_irq", "FDCAN.priority_callback"),
}
BRANCHES = {"b", "bl", "blx", "cbz", "cbnz"} | {
    "b" + condition for condition in
    ("eq", "ne", "cs", "hs", "cc", "lo", "mi", "pl", "vs", "vc", "hi", "ls", "ge", "lt", "gt", "le", "al")
}


def within(address: int, size: int, region: tuple[int, int]) -> bool:
    return size >= 0 and region[0] <= address <= address + size <= region[1]


@dataclass
class Section:
    name: str
    kind: int
    flags: int
    address: int
    offset: int
    size: int
    link: int
    alignment: int
    entry_size: int
    lma: int | None = None


@dataclass
class Symbol:
    name: str
    value: int
    size: int
    kind: int
    section: int


class Elf:
    """读取 ELF32 小端的段、符号和原始字节，避免引入第三方解析包。"""

    def __init__(self, path: Path):
        self.blob = path.read_bytes()
        if self.blob[:7] != b"\x7fELF\x01\x01\x01":
            raise ValueError("需要 ELF32 小端目标文件")
        header = struct.unpack_from("<HHIIIIIHHHHHH", self.blob, 16)
        elf_type, machine, _, _, phoff, shoff, _, _, phsize, phnum, shsize, shnum, shstr = header
        if elf_type != 2 or machine != 40:
            raise ValueError("需要已链接的 ARM ELF 可执行文件")
        raw_sections = [struct.unpack_from("<IIIIIIIIII", self.blob, shoff + i * shsize)
                        for i in range(shnum)]
        names_section = raw_sections[shstr]
        names = self.blob[names_section[4]:names_section[4] + names_section[5]]

        def string_at(data: bytes, offset: int) -> str:
            return data[offset:data.find(b"\0", offset)].decode("utf-8", errors="replace")

        self.sections = [Section(string_at(names, s[0]), s[1], s[2], s[3], s[4], s[5], s[6], s[8], s[9])
                         for s in raw_sections]
        segments = [struct.unpack_from("<IIIIIIII", self.blob, phoff + i * phsize)
                    for i in range(phnum)]
        for section in self.sections:
            for kind, offset, vma, pma, filesz, memsz, _, _ in segments:
                if kind == 1 and vma <= section.address and section.address + section.size <= vma + memsz:
                    if section.kind == 8 or (offset <= section.offset and section.offset + section.size <= offset + filesz):
                        section.lma = pma + section.address - vma
                        break
        self.symbols: list[Symbol] = []
        for section in self.sections:
            if section.kind != 2:
                continue
            strings_section = self.sections[section.link]
            strings = self.blob[strings_section.offset:strings_section.offset + strings_section.size]
            for offset in range(section.offset, section.offset + section.size, section.entry_size):
                name, value, size, info, _, index = struct.unpack_from("<IIIBBH", self.blob, offset)
                if index != 0 and name:
                    # Thumb 函数的符号值最低位为 1，指令地址需要清除此位。
                    self.symbols.append(Symbol(string_at(strings, name), value & ~1 if info & 15 == 2 else value,
                                               size, info & 15, index))
        self.by_name: dict[str, list[Symbol]] = defaultdict(list)
        for symbol in self.symbols:
            self.by_name[symbol.name].append(symbol)

    def symbol(self, name: str) -> Symbol:
        matches = self.by_name.get(name, [])
        if len(matches) != 1:
            raise ValueError(f"符号 {name} 不存在或不唯一")
        return matches[0]

    def read(self, address: int, size: int) -> bytes:
        for section in self.sections:
            if section.flags & 2 and section.kind != 8 and within(address, size, (section.address, section.address + section.size)):
                offset = section.offset + address - section.address
                return self.blob[offset:offset + size]
        raise ValueError(f"地址 0x{address:08x} 的 {size} 字节没有文件镜像")


@dataclass
class Instruction:
    address: int
    size: int
    opcode: str
    operands: str

    @property
    def base(self) -> str:
        return self.opcode.split(".")[0]


@dataclass
class Function:
    address: int
    end: int
    names: list[str]

    @property
    def name(self) -> str:
        return self.names[0]


def parse_disassembly(output: str) -> dict[int, Instruction]:
    result = {}
    pattern = re.compile(r"^\s*([0-9a-f]+):\s+((?:(?:[0-9a-f]{8}|[0-9a-f]{4}|[0-9a-f]{2})\s+)+)(\S+)(?:\s+(.*))?$", re.I)
    for line in output.splitlines():
        match = pattern.match(line)
        if not match:
            continue
        address, raw, opcode, operands = match.groups()
        if opcode.startswith("."):
            continue
        size = sum(len(word) // 2 for word in raw.split())
        result[int(address, 16)] = Instruction(int(address, 16), size, opcode.lower(), (operands or "").split("@")[0].strip())
    return result


class Audit:
    def __init__(self, elf: Elf, instructions: dict[int, Instruction]):
        self.elf = elf
        self.instructions = instructions
        self.instruction_addresses = sorted(instructions)
        self.functions: dict[int, Function] = {}
        for symbol in elf.symbols:
            if symbol.kind != 2 or not symbol.size:
                continue
            if symbol.value not in self.functions:
                self.functions[symbol.value] = Function(symbol.value, symbol.value + symbol.size, [symbol.name])
            else:
                function = self.functions[symbol.value]
                function.end = max(function.end, symbol.value + symbol.size)
                function.names.append(symbol.name)
        self.errors: list[str] = []
        self.visited: set[int] = set()
        self.edges: set[tuple[int, int]] = set()
        self.callbacks: set[tuple[int, str, str]] = set()
        self.tables = 0
        self.veneers = 0
        self.stats: dict[str, int] = {}

    def error(self, message: str) -> None:
        if message not in self.errors:
            self.errors.append(message)

    def function_at(self, address: int) -> Function | None:
        address &= ~1
        if address in self.functions:
            return self.functions[address]
        # libgcc 存在共享尾部的重叠函数，不能只按下一个符号切断函数。
        matches = [function for function in self.functions.values() if function.address <= address < function.end]
        return max(matches, key=lambda function: function.address) if matches else None

    def require_region(self, label: str, start: int, size: int, region: tuple[int, int]) -> None:
        if not within(start, size, region):
            self.error(f"{label}: 0x{start:08x}..0x{start + size:08x} 超出 0x{region[0]:08x}..0x{region[1]:08x}")

    def check_layout(self) -> None:
        values = {}
        required = ("_sccmtext", "_eccmtext", "_siccmtext", "_sfastdata", "_efastdata", "_sifastdata",
                    "_svector_ram", "_evector_ram", "_svector_flash", "_evector_flash", "_estack", "_Min_Stack_Size")
        for name in required:
            try:
                values[name] = self.elf.symbol(name).value
            except ValueError as error:
                self.error(str(error))
        for name, start_name, end_name, load_name, region in (
            ("CCM 代码", "_sccmtext", "_eccmtext", "_siccmtext", CCM),
            ("快环常量", "_sfastdata", "_efastdata", "_sifastdata", SRAM),
        ):
            if not all(key in values for key in (start_name, end_name, load_name)):
                continue
            start, end, load = values[start_name], values[end_name], values[load_name]
            self.require_region(name, start, end - start, region)
            self.require_region(name + "加载镜像", load, end - start, FLASH)
            if start % 4 or end % 4 or load % 4:
                self.error(f"{name}: 启动复制边界必须按 4 字节对齐")
            section_name = ".ccmtext" if region == CCM else ".fastdata"
            covered = [s for s in self.elf.sections if s.name == section_name and s.flags & 2 and s.kind != 8]
            if not covered or covered[0].address != start or covered[0].size != end - start or covered[0].lma != load:
                self.error(f"{name}: 复制符号未完整覆盖 {section_name} 或与 ELF 加载地址不一致")
            self.stats["ccm_bytes" if region == CCM else "fastdata_bytes"] = end - start
        ram_end = SRAM[0]
        for section in self.elf.sections:
            if not section.size or not section.flags & 2:
                continue
            if section.flags & 1:
                self.require_region("可写段 " + section.name, section.address, section.size, SRAM)
            if section.kind != 8:
                if section.lma is None:
                    self.error(f"段 {section.name} 缺少可验证的加载地址")
                else:
                    self.require_region("加载段 " + section.name, section.lma, section.size, FLASH)
            if within(section.address, section.size, SRAM):
                ram_end = max(ram_end, section.address + section.size)
            if section.name in (".data", ".bss", ".fastdata", ".vector_ram"):
                self.require_region(section.name, section.address, section.size, SRAM)
        for symbol in self.elf.symbols:
            if symbol.kind == 1 and symbol.size and CCM[0] <= symbol.value < CCM[1]:
                self.error(f"数据对象 {symbol.name} 被放进 CCM: 0x{symbol.value:08x}")
        if "_estack" in values and values["_estack"] != SRAM[1]:
            self.error("_estack 必须等于 0x20018000，不能使用 CCM 的 SRAM 别名")
        if "_estack" in values and "_Min_Stack_Size" in values:
            stack_top, stack_size = values["_estack"], values["_Min_Stack_Size"]
            self.require_region("主栈", stack_top - stack_size, stack_size, SRAM)
            for section in self.elf.sections:
                if section.flags & 2 and section.size and within(section.address, section.size, SRAM):
                    # 显式栈段本身允许占用此区间；普通数据和堆不能侵入。
                    if section.name not in (".stack", ".main_stack", "._user_heap_stack") and section.address + section.size > stack_top - stack_size:
                        self.error(f"段 {section.name} 侵入预留主栈")
            if stack_size == 0 or stack_top % 8:
                self.error("主栈必须非空且栈顶 8 字节对齐")
            self.stats["stack_bytes"] = stack_size
        self.stats["ram_extent"] = ram_end - SRAM[0]
        vector_keys = ("_svector_ram", "_evector_ram", "_svector_flash", "_evector_flash")
        if all(key in values for key in vector_keys):
            ram_start, ram_end, flash_start, flash_end = (values[key] for key in vector_keys)
            size = flash_end - flash_start
            self.require_region("运行向量表", ram_start, ram_end - ram_start, SRAM)
            self.require_region("向量表初值", flash_start, size, FLASH)
            if ram_start % 512 or ram_end - ram_start < size or size < (16 + max(IRQ_ROOTS.values()) + 1) * 4:
                self.error("向量表容量不足或 SRAM 起点未按 512 字节对齐")
            try:
                vector = self.elf.read(flash_start, size)
                if struct.unpack_from("<I", vector)[0] != SRAM[1]:
                    self.error("Flash 向量表的初始 MSP 不是 0x20018000")
                for name, irq in IRQ_ROOTS.items():
                    target = struct.unpack_from("<I", vector, 4 * (16 + irq))[0]
                    expected = self.elf.symbol(name).value | 1
                    if target != expected or not within(target & ~1, 2, CCM):
                        self.error(f"向量 {name}: 0x{target:08x}，预期 CCM Thumb 入口 0x{expected:08x}")
            except (ValueError, struct.error) as error:
                self.error(f"向量表读取失败: {error}")

    def table_bound(self, index: str, previous: list[Instruction]) -> int:
        bound = None
        for position in range(len(previous) - 1, max(-1, len(previous) - 7), -1):
            candidate = previous[position]
            compare = re.fullmatch(r"(\w+),\s*#(0x[0-9a-f]+|[0-9]+)", candidate.operands)
            if candidate.base == "cmp" and compare and compare.group(1) == index:
                # 只接受可确认的无符号上界保护，避免把未检查索引的跳表放行。
                if any(item.base == "bhi" for item in previous[position + 1:]):
                    bound = int(compare.group(2), 0)
                break
        if bound is None or bound > 255:
            raise ValueError("跳表缺少可识别的 cmp/bhi 索引上界")
        return bound

    def table_targets(self, function: Function, instruction: Instruction, previous: list[Instruction]) -> list[int]:
        match = re.fullmatch(r"\[pc,\s*(\w+)(?:,\s*lsl\s*#1)?\]", instruction.operands)
        if not match:
            raise ValueError("不支持的非 PC 相对跳表")
        bound = self.table_bound(match.group(1), previous)
        width = 1 if instruction.base == "tbb" else 2
        base = instruction.address + 4
        table = self.elf.read(base, (bound + 1) * width)
        entries = table if width == 1 else struct.unpack("<" + "H" * (bound + 1), table)
        targets = [base + 2 * item for item in entries]
        if any(not (function.address <= target < function.end and target in self.instructions) for target in targets):
            raise ValueError("跳表包含函数外或非指令入口的目标")
        self.tables += 1
        return targets

    def absolute_table_targets(self, function: Function, instruction: Instruction, previous: list[Instruction]) -> list[int] | None:
        # Debug 常用 add rN, pc, #偏移；ldr pc, [rN, 索引, lsl #2] 的绝对地址跳表。
        match = re.fullmatch(r"pc,\s*\[(\w+),\s*(\w+),\s*lsl\s*#2\]", instruction.operands)
        if instruction.base != "ldr" or not match:
            return None
        base_register, index_register = match.groups()
        if not previous:
            raise ValueError("绝对地址跳表缺少表基址")
        producer = previous[-1]
        address_match = re.fullmatch(r"(\w+),\s*pc,\s*#(0x[0-9a-f]+|[0-9]+)", producer.operands)
        if producer.base != "add" or not address_match or address_match.group(1) != base_register:
            raise ValueError("绝对地址跳表基址不是可验证的相邻 PC 相对 add 指令")
        base = ((producer.address + 4) & ~3) + int(address_match.group(2), 0)
        bound = self.table_bound(index_register, previous[:-1])
        values = struct.unpack("<" + "I" * (bound + 1), self.elf.read(base, 4 * (bound + 1)))
        targets = [value & ~1 for value in values]
        if any(not value & 1 for value in values) or any(
                not (function.address <= target < function.end and target in self.instructions) for target in targets):
            raise ValueError("绝对地址跳表包含无效 Thumb 入口或函数外目标")
        self.tables += 1
        return targets

    def literal_veneer_target(self, instruction: Instruction) -> int | None:
        # GNU ld 的 Thumb 远跳转桩：ldr.w pc, [pc, #偏移]，随后是目标地址字面量。
        match = re.fullmatch(r"pc,\s*\[pc(?:,\s*#(-?(?:0x[0-9a-f]+|[0-9]+)))?\]", instruction.operands)
        if instruction.base == "ldr" and match:
            address = ((instruction.address + 4) & ~3) + int(match.group(1) or "0", 0)
            target = struct.unpack("<I", self.elf.read(address, 4))[0]
            if not target & 1:
                raise ValueError("跳转桩目标缺少 Thumb 位")
            self.veneers += 1
            return target & ~1
        return None

    def check_closure(self, roots: tuple[str, ...] = ROOTS) -> None:
        queue: deque[tuple[int, str]] = deque()
        for name in roots:
            try:
                queue.append((self.elf.symbol(name).value, "根 " + name))
            except ValueError as error:
                self.error(str(error))
        while queue:
            address, origin = queue.popleft()
            function = self.function_at(address)
            if function is None:
                self.error(f"{origin}: 无法解析目标 0x{address:08x} 的函数范围")
                continue
            if function.address in self.visited:
                continue
            self.visited.add(function.address)
            self.require_region(origin + " -> " + function.name, function.address, function.end - function.address, CCM)
            lo = bisect_left(self.instruction_addresses, function.address)
            hi = bisect_left(self.instruction_addresses, function.end)
            body = [self.instructions[item] for item in self.instruction_addresses[lo:hi]]
            if not body or body[0].address != function.address:
                self.error(f"{function.name}: 无法反汇编函数入口")
            indirect_count = 0
            for index, instruction in enumerate(body):
                origin = f"{function.name}+0x{instruction.address - function.address:x}"
                target = None
                base, operands = instruction.base, instruction.operands
                if base in BRANCHES:
                    match = re.search(r"(?:^|,\s*)(?:0x)?([0-9a-f]+)\s*(?:<[^>]+>)?$", operands)
                    if match:
                        target = int(match.group(1), 16)
                    elif base != "blx":
                        self.error(f"{origin}: 无法解析直接跳转 {instruction.opcode} {operands}")
                if base in ("tbb", "tbh"):
                    try:
                        self.table_targets(function, instruction, body[:index])
                    except ValueError as error:
                        self.error(f"{origin}: {error}")
                    continue
                if base == "ldr" and operands.startswith("pc,"):
                    try:
                        if self.absolute_table_targets(function, instruction, body[:index]) is not None:
                            continue
                    except ValueError as error:
                        self.error(f"{origin}: {error}")
                        continue
                if base == "bx" and operands == "lr":
                    continue
                if base.startswith("pop") or (base.startswith("ldm") and operands.startswith("sp!")):
                    continue
                if base == "ldr" and re.match(r"pc,\s*\[sp\],\s*#4$", operands):
                    continue
                if target is None:
                    try:
                        target = self.literal_veneer_target(instruction)
                    except ValueError as error:
                        self.error(f"{origin}: {error}")
                        continue
                indirect = base in ("bx", "blx") or (
                    re.match(r"(?:ldr|mov|add|sub)", base) and re.match(r"pc(?:,|\s)", operands)) or (
                    base.startswith("ldm") and re.search(r"\bpc\b", operands))
                if target is None and indirect:
                    matches = [(name, CALLBACKS[name]) for name in function.names if name in CALLBACKS]
                    indirect_count += 1
                    if len(matches) != 1 or indirect_count > 1 or base not in ("bx", "blx"):
                        self.error(f"{origin}: 未批准的间接跳转 {instruction.opcode} {operands}")
                        continue
                    _, (callee, contract) = matches[0]
                    try:
                        target = self.elf.symbol(callee).value
                        self.callbacks.add((instruction.address, contract, callee))
                    except ValueError as error:
                        self.error(f"{origin}: {error}")
                if target is not None:
                    target &= ~1
                    if function.address <= target < function.end:
                        if target not in self.instructions:
                            self.error(f"{origin}: 分支落入非指令地址 0x{target:08x}")
                        continue
                    self.edges.add((instruction.address, target))
                    queue.append((target, origin))

    def print_result(self) -> None:
        status = "FAIL" if self.errors else "PASS"
        print(f"CCM audit {status}: {len(self.visited)} functions, {len(self.edges)} edges, "
              f"{len(self.callbacks)} callback contracts, {self.tables} jump tables, {self.veneers} veneers")
        if "ccm_bytes" in self.stats:
            print(f"CCM {self.stats['ccm_bytes']}/32768 bytes; SRAM constants {self.stats.get('fastdata_bytes', 0)} bytes; "
                  f"SRAM sections extent {self.stats.get('ram_extent', 0)}/98304 bytes; "
                  f"main stack {self.stats.get('stack_bytes', 0)} bytes")
        for _, contract, callee in sorted(self.callbacks):
            print(f"  callback contract: {contract} -> {callee}")
        for error in self.errors:
            print("  ERROR: " + error)

    def report(self) -> dict:
        return {
            "passed": not self.errors,
            "说明": "静态检查直接调用、尾跳转、已识别的有界跳表及明确回调绑定契约；不替代硬件时序实测。",
            "regions": {"CCM": list(CCM), "SRAM": list(SRAM), "FLASH": list(FLASH)},
            "stats": dict(self.stats, reachable_functions=len(self.visited), edges=len(self.edges),
                          callback_contracts=len(self.callbacks), jump_tables=self.tables, veneers=self.veneers),
            "roots": list(ROOTS),
            "functions": [{"address": f"0x{address:08x}", "size": self.functions[address].end - address,
                           "names": self.functions[address].names} for address in sorted(self.visited)],
            "edges": [{"instruction": f"0x{source:08x}", "target": f"0x{target:08x}"}
                      for source, target in sorted(self.edges)],
            "callback_contracts": [{"instruction": f"0x{source:08x}", "binding": binding, "target": target}
                                   for source, binding, target in sorted(self.callbacks)],
            "sections": [{"name": section.name, "address": f"0x{section.address:08x}", "size": section.size,
                          "load_address": f"0x{section.lma:08x}" if section.lma is not None else None}
                         for section in self.elf.sections if section.flags & 2 and section.size],
            "errors": self.errors,
        }


def cross_check_nm(audit: Audit, output: str) -> None:
    # 可选地与 GNU nm 独立解析结果比对核心符号，防止 ELF 解析错误被静默放行。
    values = {}
    for line in output.splitlines():
        match = re.fullmatch(r"\s*([0-9a-f]+)\s+\S\s+(.+)", line, re.I)
        if match:
            values[match.group(2)] = int(match.group(1), 16)
    for name in ROOTS + ("_sccmtext", "_eccmtext", "_siccmtext", "_estack"):
        try:
            symbol = audit.elf.symbol(name)
        except ValueError:
            continue
        value = values.get(name)
        if value is not None and symbol.kind == 2:
            value &= ~1
        if value != symbol.value:
            audit.error(f"GNU nm 与 ELF 解析结果不一致: {name}")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("elf", type=Path)
    parser.add_argument("--objdump", default="arm-none-eabi-objdump", help="GNU ARM objdump 路径")
    parser.add_argument("--nm", help="可选的 GNU ARM nm 路径，用于交叉检查核心符号")
    parser.add_argument("--report", type=Path, help="将可复查的调用闭包和布局写入 JSON 文件")
    args = parser.parse_args()
    try:
        result = subprocess.run([args.objdump, "-d", "--wide", str(args.elf)], check=True,
                                stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
                                encoding="utf-8", errors="replace")
        audit = Audit(Elf(args.elf), parse_disassembly(result.stdout))
        audit.check_layout()
        audit.check_closure()
        if args.nm:
            nm_result = subprocess.run([args.nm, "--numeric-sort", "--defined-only", str(args.elf)], check=True,
                                       stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
                                       encoding="utf-8", errors="replace")
            cross_check_nm(audit, nm_result.stdout)
        if args.report:
            args.report.parent.mkdir(parents=True, exist_ok=True)
            args.report.write_text(json.dumps(audit.report(), ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        audit.print_result()
        return 1 if audit.errors else 0
    except (OSError, ValueError, struct.error, subprocess.CalledProcessError) as error:
        print(f"CCM audit ERROR: {error}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
