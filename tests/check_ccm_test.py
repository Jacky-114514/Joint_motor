"""CCM 静态审计器的正反例；不需要 ARM 工具链和目标板。"""

import importlib.util
from pathlib import Path
import struct
import sys
import unittest


MODULE_PATH = Path(__file__).resolve().parents[1] / "tools" / "check_ccm.py"
SPEC = importlib.util.spec_from_file_location("check_ccm", MODULE_PATH)
ccm = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = ccm
SPEC.loader.exec_module(ccm)


class FixtureElf:
    def __init__(self, functions=()):
        self.symbols = [ccm.Symbol(name, address, size, 2, 1) for name, address, size in functions]
        self.sections = []
        self.memory = {}

    def symbol(self, name):
        matches = [symbol for symbol in self.symbols if symbol.name == name]
        if len(matches) != 1:
            raise ValueError(f"符号不存在或不唯一: {name}")
        return matches[0]

    def read(self, address, size):
        try:
            return bytes(self.memory[address + i] for i in range(size))
        except KeyError as error:
            raise ValueError("测试镜像缺失") from error

    def write(self, address, data):
        self.memory.update({address + i: value for i, value in enumerate(data)})

    def define(self, name, value):
        self.symbols.append(ccm.Symbol(name, value, 0, 0, 0xFFF1))


def instructions(*rows):
    return {address: ccm.Instruction(address, 2, opcode, operands) for address, opcode, operands in rows}


class ClosureTests(unittest.TestCase):
    def run_audit(self, functions, rows, root="root", memory=()):
        elf = FixtureElf(functions)
        for address, data in memory:
            elf.write(address, data)
        audit = ccm.Audit(elf, instructions(*rows))
        audit.check_closure((root,))
        return audit

    def test_direct_call_and_tail_call_are_followed(self):
        audit = self.run_audit(
            [("root", 0x10000000, 4), ("callee", 0x10000010, 4), ("tail", 0x10000020, 2)],
            [(0x10000000, "bl", "10000010 <callee>"), (0x10000002, "bx", "lr"),
             (0x10000010, "b.w", "10000020 <tail>"), (0x10000020, "bx", "lr")])
        self.assertEqual(audit.errors, [])
        self.assertEqual(len(audit.visited), 3)

    def test_flash_tail_call_fails(self):
        audit = self.run_audit(
            [("root", 0x10000000, 4), ("flash", 0x08000010, 2)],
            [(0x10000000, "b.w", "8000010 <flash>"), (0x08000010, "bx", "lr")])
        self.assertTrue(any("flash" in error for error in audit.errors))

    def test_unknown_indirect_branch_fails(self):
        audit = self.run_audit([("root", 0x10000000, 2)], [(0x10000000, "blx", "r3")])
        self.assertTrue(any("未批准" in error for error in audit.errors))

    def test_explicit_callback_target_is_audited(self):
        audit = self.run_audit(
            [("BSP_ADC_IRQHandler", 0x10000000, 2), ("Tasks_ControlFastCallback", 0x08000010, 2)],
            [(0x10000000, "blx", "r3"), (0x08000010, "bx", "lr")], root="BSP_ADC_IRQHandler")
        self.assertEqual(len(audit.callbacks), 1)
        self.assertTrue(any("Tasks_ControlFastCallback" in error for error in audit.errors))

    def test_second_callback_site_requires_review(self):
        audit = self.run_audit(
            [("BSP_ADC_IRQHandler", 0x10000000, 4), ("Tasks_ControlFastCallback", 0x10000010, 2)],
            [(0x10000000, "blx", "r3"), (0x10000002, "blx", "r3"), (0x10000010, "bx", "lr")],
            root="BSP_ADC_IRQHandler")
        self.assertTrue(any("未批准" in error for error in audit.errors))

    def test_literal_veneer_is_resolved_to_flash_target(self):
        audit = self.run_audit(
            [("root", 0x10000000, 4), ("veneer", 0x10000010, 8), ("flash", 0x08000010, 2)],
            [(0x10000000, "bl", "10000010 <veneer>"), (0x10000010, "ldr.w", "pc, [pc]"),
             (0x08000010, "bx", "lr")], memory=[(0x10000014, struct.pack("<I", 0x08000011))])
        self.assertEqual(audit.veneers, 1)
        self.assertTrue(any("flash" in error for error in audit.errors))

    def test_overlapping_libgcc_entries_keep_shared_tail(self):
        audit = self.run_audit(
            [("root", 0x10000000, 12), ("alias", 0x10000004, 8), ("flash", 0x08000010, 2)],
            [(0x10000000, "b", "10000004 <alias>"), (0x10000004, "mov", "r0, r1"),
             (0x10000006, "bl", "8000010 <flash>"), (0x1000000A, "bx", "lr"), (0x08000010, "bx", "lr")])
        self.assertTrue(any("flash" in error for error in audit.errors))

    def test_pop_and_exception_return_are_not_callbacks(self):
        audit = self.run_audit([("root", 0x10000000, 8)],
                               [(0x10000000, "pop", "{r4, pc}"), (0x10000002, "bx", "lr"),
                                (0x10000004, "ldr.w", "pc, [sp], #4")])
        self.assertEqual(audit.errors, [])

    def test_non_stack_ldm_to_pc_is_not_ignored(self):
        audit = self.run_audit([("root", 0x10000000, 4)],
                               [(0x10000000, "ldmia.w", "r0!, {r1, pc}")])
        self.assertTrue(any("未批准" in error for error in audit.errors))

    def test_bounded_tbb_and_invalid_table_destination(self):
        functions = [("root", 0x10000000, 0x20)]
        rows = [(0x10000000, "cmp", "r3, #1"), (0x10000002, "bhi", "10000012 <root+0x12>"),
                (0x10000004, "tbb", "[pc, r3]"), (0x10000010, "bx", "lr"), (0x10000012, "bx", "lr")]
        good = self.run_audit(functions, rows, memory=[(0x10000008, b"\x04\x05")])
        self.assertEqual(good.errors, [])
        self.assertEqual(good.tables, 1)
        bad = self.run_audit(functions, rows, memory=[(0x10000008, b"\x04\xff")])
        self.assertTrue(any("跳表包含" in error for error in bad.errors))

    def test_unbounded_tbb_fails(self):
        audit = self.run_audit([("root", 0x10000000, 4)], [(0x10000000, "tbb", "[pc, r3]")])
        self.assertTrue(any("索引上界" in error for error in audit.errors))

    def test_debug_absolute_table_and_thumb_bit(self):
        functions = [("root", 0x10000000, 0x20)]
        rows = [(0x10000000, "cmp", "r3, #1"), (0x10000002, "bhi", "1000001a <root+0x1a>"),
                (0x10000004, "add", "r2, pc, #4"), (0x10000006, "ldr.w", "pc, [r2, r3, lsl #2]"),
                (0x10000018, "bx", "lr"), (0x1000001A, "bx", "lr")]
        good = self.run_audit(functions, rows, memory=[(0x1000000C, struct.pack("<II", 0x10000019, 0x1000001B))])
        self.assertEqual(good.errors, [])
        self.assertEqual(good.tables, 1)
        bad = self.run_audit(functions, rows, memory=[(0x1000000C, struct.pack("<II", 0x10000018, 0x1000001B))])
        self.assertTrue(any("无效 Thumb" in error for error in bad.errors))


class LayoutTests(unittest.TestCase):
    def fixture(self):
        elf = FixtureElf([(name, 0x10000000 + 4 * i, 4) for i, name in enumerate(ccm.ROOTS)])
        for name, value in {
                "_sccmtext": 0x10000000, "_eccmtext": 0x10000100, "_siccmtext": 0x08000200,
                "_sfastdata": 0x20000200, "_efastdata": 0x20000240, "_sifastdata": 0x08000300,
                "_svector_ram": 0x20000000, "_evector_ram": 0x200001D8,
                "_svector_flash": 0x08000000, "_evector_flash": 0x080001D8,
                "_estack": 0x20018000, "_Min_Stack_Size": 0x1000}.items():
            elf.define(name, value)

        def section(name, address, size, flags, lma=None, kind=1):
            return ccm.Section(name, kind, flags, address, 0, size, 0, 4, 0, lma)

        elf.sections = [section(".isr_vector", 0x08000000, 0x1D8, 2, 0x08000000),
                        section(".ccmtext", 0x10000000, 0x100, 6, 0x08000200),
                        section(".fastdata", 0x20000200, 0x40, 2, 0x08000300),
                        section(".vector_ram", 0x20000000, 0x200, 3, kind=8),
                        section(".data", 0x20000240, 0x40, 3, 0x08000340),
                        section(".bss", 0x20000280, 0x40, 3, kind=8)]
        vector = bytearray(0x1D8)
        struct.pack_into("<I", vector, 0, 0x20018000)
        for name, irq in ccm.IRQ_ROOTS.items():
            struct.pack_into("<I", vector, 4 * (16 + irq), elf.symbol(name).value | 1)
        elf.write(0x08000000, vector)
        return elf

    def check(self, elf):
        audit = ccm.Audit(elf, {})
        audit.check_layout()
        return audit

    def test_complete_layout_passes(self):
        self.assertEqual(self.check(self.fixture()).errors, [])

    def test_truncated_copy_region_fails(self):
        elf = self.fixture()
        elf.symbol("_eccmtext").value -= 4
        self.assertTrue(any("未完整覆盖" in error for error in self.check(elf).errors))

    def test_any_flash_load_overflow_fails(self):
        elf = self.fixture()
        next(section for section in elf.sections if section.name == ".data").lma = 0x0801FFF0
        self.assertTrue(any("加载段 .data" in error for error in self.check(elf).errors))

    def test_stack_top_in_ccm_alias_fails(self):
        elf = self.fixture()
        elf.symbol("_estack").value = 0x20020000
        self.assertTrue(any("_estack" in error for error in self.check(elf).errors))

    def test_vector_to_flash_fails(self):
        elf = self.fixture()
        elf.write(0x08000000 + 4 * (16 + ccm.IRQ_ROOTS["ADC3_IRQHandler"]), struct.pack("<I", 0x08001001))
        self.assertTrue(any("向量 ADC3_IRQHandler" in error for error in self.check(elf).errors))

    def test_object_in_ccm_fails(self):
        elf = self.fixture()
        elf.symbols.append(ccm.Symbol("bad_buffer", 0x10000080, 16, 1, 1))
        self.assertTrue(any("bad_buffer" in error for error in self.check(elf).errors))

    def test_heap_stack_placeholder_does_not_double_count_stack(self):
        elf = self.fixture()
        elf.sections.append(ccm.Section("._user_heap_stack", 8, 3, 0x20016E00, 0, 0x1200, 0, 8, 0))
        self.assertEqual(self.check(elf).errors, [])


class ParserTests(unittest.TestCase):
    def test_data_directives_are_not_instructions(self):
        parsed = ccm.parse_disassembly("""
10000000 <root>:
10000000: f000 f802  bl 10000008 <callee>
10000004: 08000001   .word 0x08000001
10000008: 4770       bx lr
""")
        self.assertEqual(list(parsed), [0x10000000, 0x10000008])
        self.assertEqual(parsed[0x10000000].size, 4)


if __name__ == "__main__":
    unittest.main()
