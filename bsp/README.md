# Board support package status
The previous source used hard-coded MMIO addresses and pointer truncation. Those accesses have been removed.
The current BSP functions are inert host stubs and must not be interpreted as a hardware driver.
A real board port requires a named MCU/SoC, vendor reference manual, register definitions, linker map,
interrupt model, DMA coherency rules, electrical interface specification, and bench/HIL validation.
