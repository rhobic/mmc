/* STM32G431VB (inside the STSPIN32G4): 128 KB flash in one bank of 2 KB
   pages, 32 KB SRAM. The last flash page holds the persisted parameter blob
   (mmc-drive nvparam), so the linker never sees it. SRAM1 (16 KB) + SRAM2
   (6 KB) + the CCM SRAM (10 KB), which this part also maps at 0x2000_5800,
   are one contiguous 32 KB block — the factory image's stack top is
   0x2000_8000 too. */
MEMORY
{
  FLASH : ORIGIN = 0x08000000, LENGTH = 126K
  RAM   : ORIGIN = 0x20000000, LENGTH = 32K
}
