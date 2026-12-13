/*
******************************************************************************
**

**  File        : LinkerScript.ld
**
**  Author		: STM32CubeMX
**
**  Abstract    : Linker script for STM32G474CBTx series
**                128 KB Flash、96 KB 普通 SRAM、32 KB CCM
**
**                Set heap size, stack size and stack location according
**                to application requirements.
**
**                Set memory bank area and size if external memory is used.
**
**  Target      : STMicroelectronics STM32
**
**  Distribution: The file is distributed “as is,” without any warranty
**                of any kind.
**
*****************************************************************************
** @attention
**
** <h2><center>&copy; COPYRIGHT(c) 2025 STMicroelectronics</center></h2>
**
** Redistribution and use in source and binary forms, with or without modification,
** are permitted provided that the following conditions are met:
**   1. Redistributions of source code must retain the above copyright notice,
**      this list of conditions and the following disclaimer.
**   2. Redistributions in binary form must reproduce the above copyright notice,
**      this list of conditions and the following disclaimer in the documentation
**      and/or other materials provided with the distribution.
**   3. Neither the name of STMicroelectronics nor the names of its contributors
**      may be used to endorse or promote products derived from this software
**      without specific prior written permission.
**
** THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
** AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
** IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
** DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
** FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
** DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
** SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
** CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
** OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
** OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
**
*****************************************************************************
*/

/* Entry Point */
ENTRY(Reset_Handler)

/* Specify the memory areas */
MEMORY
{
RAM (xrw)      : ORIGIN = 0x20000000, LENGTH = 96K
CCMRAM (rx)    : ORIGIN = 0x10000000, LENGTH = 32K
FLASH (rx)     : ORIGIN = 0x08000000, LENGTH = 128K
}

/* Highest address of the user mode stack */
_estack = ORIGIN(RAM) + LENGTH(RAM);    /* 栈顶为 0x20018000，不使用 CCM 的 SRAM 别名 */
/* Generate a link error if heap and stack don't fit into RAM */
_Min_Heap_Size = 0x200;      /* required amount of heap  */
_Min_Stack_Size = 0x1000; /* required amount of stack */

/* Define output sections */
SECTIONS
{
  /* The startup code goes first into FLASH */
  .isr_vector :
  {
    . = ALIGN(4);
    _svector_flash = .;
    KEEP(*(.isr_vector)) /* Startup code */
    . = ALIGN(4);
    _evector_flash = .;
  } >FLASH

  /* CCM 初始化前的 NMI/HardFault 也必须能关断 PWM，此入口始终在 Flash。 */
  .early_text :
  {
    *(.text.BSP_PWM_FatalDisable)
    . = ALIGN(4);
  } >FLASH

  /* 手工维护的快环代码及依赖；必须先于通用 .text 收集。
   * 运行地址在 CCM，烧录镜像仍在 Flash，Reset_Handler 负责逐字复制。
   * 库中的共享汇编代码按整个成员迁移，避免遗漏函数间的内部跳转。
   * 新增快环依赖后需通过 tools/check_ccm.py 的链接后审计。 */
  .ccmtext : ALIGN(8)
  {
    _sccmtext = .;
    *(.text.ADC1_2_IRQHandler .text.ADC3_IRQHandler)
    *(.text.TIM1_UP_TIM16_IRQHandler .text.TIM7_DAC_IRQHandler)
    *(.text.FDCAN1_IT1_IRQHandler)
    *bsp_adc.c.obj(.text*)
    *bsp_pwm.c.obj(.text*)
    *bsp_system.c.obj(.text*)
    *bsp_cordic.c.obj(.text*)
    *current_sense.c.obj(.text*)
    *motor_power.c.obj(.text*)
    *pid.c.obj(.text*)
    *motor_math.c.obj(.text*)
    *motor_control.c.obj(.text*)
    *control_fast.c.obj(.text*)
    *control_exchange.c.obj(.text*)

    /* STOP 的高优先级路径不经过 RTOS，普通 CAN 收发和协议任务仍在 Flash。 */
    *bsp_fdcan.c.obj(.text.BSP_FDCAN_PriorityIRQHandler .text.read_frame* .text.valid_id*)
    *task_comm.c.obj(.text.receive_stop_irq*)
    *host_protocol.c.obj(.text.HostProtocol_IsStopFrame*)
    *(.text.HAL_FDCAN_GetRxMessage .text.HAL_FDCAN_GetRxFifoFillLevel)
    *(.text.HAL_NVIC_SetPendingIRQ .text.__NVIC_SetPendingIRQ .text.NVIC_SetPendingIRQ)

    *libm.a:libm_a-wf_fmod.o(.text*)
    *libm.a:libm_a-wf_sqrt.o(.text*)
    *libm.a:libm_a-ef_fmod.o(.text*)
    *libm.a:libm_a-ef_sqrt.o(.text*)
    *libm.a:libm_a-sf_fmin.o(.text*)
    *libm.a:libm_a-sf_fmax.o(.text*)
    *libm.a:libm_a-sf_fpclassify.o(.text*)
    *libgcc.a:_arm_addsubsf3.o(.text*)
    *(.text.memcpy .text.memset .text.memcmp .text.__errno)
    *(.RamFunc .RamFunc*)
    . = ALIGN(8);
    _eccmtext = .;
  } >CCMRAM AT>FLASH
  _siccmtext = LOADADDR(.ccmtext);

  /* The program code and other data goes into FLASH */
  .text :
  {
    . = ALIGN(4);
    *(.text)           /* .text sections (code) */
    *(.text*)          /* .text* sections (code) */
    *(.glue_7)         /* glue arm to thumb code */
    *(.glue_7t)        /* glue thumb to arm code */
    *(.eh_frame)

    KEEP (*(.init))
    KEEP (*(.fini))

    . = ALIGN(4);
    _etext = .;        /* define a global symbols at end of code */
  } >FLASH

  .ARM.extab (READONLY) : /* The "READONLY" keyword is only supported in GCC11 and later, remove it if using GCC10 or earlier. */
  {
    . = ALIGN(4);
    *(.ARM.extab* .gnu.linkonce.armextab.*)
    . = ALIGN(4);
  } >FLASH

  .ARM (READONLY) : /* The "READONLY" keyword is only supported in GCC11 and later, remove it if using GCC10 or earlier. */
  {
    . = ALIGN(4);
    __exidx_start = .;
    *(.ARM.exidx*)
    __exidx_end = .;
    . = ALIGN(4);
  } >FLASH

  .preinit_array (READONLY) : /* The "READONLY" keyword is only supported in GCC11 and later, remove it if using GCC10 or earlier. */
  {
    . = ALIGN(4);
    PROVIDE_HIDDEN (__preinit_array_start = .);
    KEEP (*(.preinit_array*))
    PROVIDE_HIDDEN (__preinit_array_end = .);
    . = ALIGN(4);
  } >FLASH

  .init_array (READONLY) : /* The "READONLY" keyword is only supported in GCC11 and later, remove it if using GCC10 or earlier. */
  {
    . = ALIGN(4);
    PROVIDE_HIDDEN (__init_array_start = .);
    KEEP (*(SORT(.init_array.*)))
    KEEP (*(.init_array*))
    PROVIDE_HIDDEN (__init_array_end = .);
    . = ALIGN(4);
  } >FLASH

  .fini_array (READONLY) : /* The "READONLY" keyword is only supported in GCC11 and later, remove it if using GCC10 or earlier. */
  {
    . = ALIGN(4);
    PROVIDE_HIDDEN (__fini_array_start = .);
    KEEP (*(SORT(.fini_array.*)))
    KEEP (*(.fini_array*))
    PROVIDE_HIDDEN (__fini_array_end = .);
    . = ALIGN(4);
  } >FLASH

  /* 中断向量运行副本放普通 SRAM，按当前向量表大小保留并满足 512 字节对齐。 */
  .vector_ram (NOLOAD) : ALIGN(512)
  {
    _svector_ram = .;
    . += SIZEOF(.isr_vector);
    _evector_ram = .;
    . = ALIGN(512);
  } >RAM

  /* 常量表与控制参数也从普通 SRAM 读取；代码内的指令常量池仍属于 .ccmtext。
   * 集中收集所有 .rodata，避免快环新增常量时遗漏。初始化镜像保存在 Flash。 */
  .fastdata : ALIGN(8)
  {
    _sfastdata = .;
    *(.rodata .rodata*)
    . = ALIGN(8);
    _efastdata = .;
  } >RAM AT>FLASH
  _sifastdata = LOADADDR(.fastdata);

  /* used by the startup to initialize data */
  _sidata = LOADADDR(.data);

  /* Initialized data sections goes into RAM, load LMA copy after code */
  .data :
  {
    . = ALIGN(4);
    _sdata = .;        /* create a global symbol at data start */
    *(.data)           /* .data sections */
    *(.data*)          /* .data* sections */

    . = ALIGN(4);
  } >RAM AT> FLASH

 /* Initialized TLS data section */
  .tdata : ALIGN(4)
  {
    *(.tdata .tdata.* .gnu.linkonce.td.*)
    . = ALIGN(4);
    _edata = .;        /* define a global symbol at data end */
    PROVIDE(__data_end = .);
    PROVIDE(__tdata_end = .);
  } >RAM AT> FLASH

  PROVIDE( __tdata_start = ADDR(.tdata) );
  PROVIDE( __tdata_size = __tdata_end - __tdata_start );

  PROVIDE( __data_start = ADDR(.data) );
  PROVIDE( __data_size = __data_end - __data_start );

  PROVIDE( __tdata_source = LOADADDR(.tdata) );
  PROVIDE( __tdata_source_end = LOADADDR(.tdata) + SIZEOF(.tdata) );
  PROVIDE( __tdata_source_size = __tdata_source_end - __tdata_source );

  PROVIDE( __data_source = LOADADDR(.data) );
  PROVIDE( __data_source_end = __tdata_source_end );
  PROVIDE( __data_source_size = __data_source_end - __data_source );
  /* Uninitialized data section */
  .tbss (NOLOAD) : ALIGN(4)
  {
     /* This is used by the startup in order to initialize the .bss secion */
    _sbss = .;         /* define a global symbol at bss start */
    __bss_start__ = _sbss;
    *(.tbss .tbss.*)
    . = ALIGN(4);
    PROVIDE( __tbss_end = . );
  } >RAM

  PROVIDE( __tbss_start = ADDR(.tbss) );
  PROVIDE( __tbss_size = __tbss_end - __tbss_start );
  PROVIDE( __tbss_offset = ADDR(.tbss) - ADDR(.tdata) );

  PROVIDE( __tls_base = __tdata_start );
  PROVIDE( __tls_end = __tbss_end );
  PROVIDE( __tls_size = __tls_end - __tls_base );
  PROVIDE( __tls_align = MAX(ALIGNOF(.tdata), ALIGNOF(.tbss)) );
  PROVIDE( __tls_size_align = (__tls_size + __tls_align - 1) & ~(__tls_align - 1) );
  PROVIDE( __arm32_tls_tcb_offset = MAX(8, __tls_align) );
  PROVIDE( __arm64_tls_tcb_offset = MAX(16, __tls_align) );

  .bss (NOLOAD) : ALIGN(4)
  {
    *(.bss)
    *(.bss*)
    *(COMMON)

      . = ALIGN(4);
    _ebss = .;         /* define a global symbol at bss end */
    __bss_end__ = _ebss;
      PROVIDE( __bss_end = .);
  } >RAM
  PROVIDE( __non_tls_bss_start = ADDR(.bss) );

  PROVIDE( __bss_start = __tbss_start );
  PROVIDE( __bss_size = __bss_end - __bss_start );

  /* User_heap_stack section, used to check that there is enough RAM left */
  ._user_heap_stack (NOLOAD) :
  {
    . = ALIGN(8);
    PROVIDE ( end = . );
    PROVIDE ( _end = . );
    . = . + _Min_Heap_Size;
    . = . + _Min_Stack_Size;
    . = ALIGN(8);
  } >RAM

  /* 同时校验运行区、复制对齐和烧录镜像，禁止误占 CCM 的 0x20018000 别名。 */
  ASSERT(_estack == 0x20018000, "MSP must remain in ordinary SRAM")
  ASSERT(_eccmtext <= ORIGIN(CCMRAM) + LENGTH(CCMRAM), "CCM code overflow")
  ASSERT((_sccmtext % 4) == 0 && (_eccmtext % 4) == 0 && (_siccmtext % 4) == 0,
         "CCM copy must be word aligned")
  ASSERT((_sfastdata % 4) == 0 && (_efastdata % 4) == 0 && (_sifastdata % 4) == 0,
         "Constant copy must be word aligned")
  ASSERT((_svector_ram % 512) == 0 && SIZEOF(.isr_vector) <= 512,
         "Revisit vector alignment after changing MCU")
  ASSERT(ADDR(._user_heap_stack) + SIZEOF(._user_heap_stack) <= _estack,
         "SRAM data, heap and stack overflow")
  ASSERT(LOADADDR(.tdata) + SIZEOF(.tdata) <= ORIGIN(FLASH) + LENGTH(FLASH),
         "Flash load image overflow")


  /* Remove information from the standard libraries */
  /DISCARD/ :
  {
    libc.a:* ( * )
    libm.a:* ( * )
    libgcc.a:* ( * )
  }

}
