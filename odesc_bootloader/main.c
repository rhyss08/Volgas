// Volgas CAN bootloader for the ODESC (STM32F405, ODrive v3.6 layout).
//
// Lives in flash sector 0 and is never rewritten over CAN. ODrive is built for BL_APP_ADDR; sector 1
// holds the app record (magic, size, crc). Runs on the reset-default 16 MHz HSI clock and touches only
// CAN1 on PB8 (RX) / PB9 (TX), the CRC unit and the flash: every other pin stays in its reset state,
// so the gate drivers and the brake resistor FETs stay off. RAM use is kept to the top 8 KB so ODrive's
// .noinit reboot cookie (low RAM) survives a pass through the bootloader.
#include <stdint.h>
#include "stm32f4xx.h"
#include "odesc_boot_protocol.h"

typedef struct {
  uint32_t magic, size, crc, check;   // check = ~magic
} AppRecord;

static uint8_t block[BL_BLOCK_MAX] __attribute__((aligned(4)));
static uint32_t blockOffset, blockLen, blockHave;
static uint32_t imageSize, nextOffset;
static int begun;

// ---------- time (SysTick at 1 ms on 16 MHz) ----------
static uint32_t ms;
static void tick(void) {
  if (SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) ms++;
}

// ---------- CRC unit (p must be 4-byte aligned: flash addresses and block[]) ----------
static uint32_t crcWords(const uint8_t* p, uint32_t len) {
  const uint32_t* w = (const uint32_t*)p;
  CRC->CR = CRC_CR_RESET;
  for (uint32_t i = 0; i < len / 4; i++) CRC->DR = w[i];
  return CRC->DR;
}

// ---------- CAN1 ----------
static void canInit(void) {
  RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
  RCC->APB1ENR |= RCC_APB1ENR_CAN1EN;
  (void)RCC->APB1ENR;
  // PB8 / PB9 alternate function 9
  GPIOB->MODER = (GPIOB->MODER & ~(0xFu << 16)) | (0xAu << 16);
  GPIOB->OSPEEDR |= (0xFu << 16);
  GPIOB->AFR[1] = (GPIOB->AFR[1] & ~0xFFu) | 0x99u;

  CAN1->MCR = CAN_MCR_INRQ;
  while (!(CAN1->MSR & CAN_MSR_INAK)) {}
  CAN1->MCR = CAN_MCR_INRQ | CAN_MCR_ABOM;
  // 16 MHz, prescaler 1, 1 + 12 + 3 = 16 tq -> 1 Mbit/s, sample point 81 %
  CAN1->BTR = (0u << CAN_BTR_BRP_Pos) | (11u << CAN_BTR_TS1_Pos) | (2u << CAN_BTR_TS2_Pos) | (2u << CAN_BTR_SJW_Pos);
  // filter bank 0: 32-bit mask, everything into FIFO 0
  CAN1->FMR |= CAN_FMR_FINIT;
  CAN1->FA1R &= ~1u;
  CAN1->FM1R &= ~1u;
  CAN1->FS1R |= 1u;
  CAN1->FFA1R &= ~1u;
  CAN1->sFilterRegister[0].FR1 = 0;
  CAN1->sFilterRegister[0].FR2 = 0;
  CAN1->FA1R |= 1u;
  CAN1->FMR &= ~CAN_FMR_FINIT;
  CAN1->MCR &= ~CAN_MCR_INRQ;
  uint32_t t0 = ms;
  while ((CAN1->MSR & CAN_MSR_INAK) && ms - t0 < 50) tick();
}

static void canSend(uint32_t id, const uint8_t* d, uint32_t len) {
  uint32_t t0 = ms;
  while (!(CAN1->TSR & CAN_TSR_TME0)) {
    tick();
    if (ms - t0 > 20) return;   // nobody acknowledging: drop it
  }
  CAN1->sTxMailBox[0].TDTR = len;
  CAN1->sTxMailBox[0].TDLR = (uint32_t)d[0] | ((uint32_t)d[1] << 8) | ((uint32_t)d[2] << 16) | ((uint32_t)d[3] << 24);
  CAN1->sTxMailBox[0].TDHR = (uint32_t)d[4] | ((uint32_t)d[5] << 8) | ((uint32_t)d[6] << 16) | ((uint32_t)d[7] << 24);
  CAN1->sTxMailBox[0].TIR = (id << CAN_TI0R_STID_Pos) | CAN_TI0R_TXRQ;
}

static int canReceive(uint32_t* id, uint8_t* d, uint32_t* len) {
  if (!(CAN1->RF0R & CAN_RF0R_FMP0)) return 0;
  uint32_t rir = CAN1->sFIFOMailBox[0].RIR;
  *len = CAN1->sFIFOMailBox[0].RDTR & 0xF;
  uint32_t lo = CAN1->sFIFOMailBox[0].RDLR, hi = CAN1->sFIFOMailBox[0].RDHR;
  CAN1->RF0R |= CAN_RF0R_RFOM0;
  if (rir & (CAN_RI0R_IDE | CAN_RI0R_RTR)) return 0;
  *id = rir >> CAN_RI0R_STID_Pos;
  for (int i = 0; i < 4; i++) {
    d[i] = (uint8_t)(lo >> (8 * i));
    d[4 + i] = (uint8_t)(hi >> (8 * i));
  }
  return 1;
}

static void put32(uint8_t* p, uint32_t v) {
  p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}
static uint32_t get32(const uint8_t* p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void ack(uint8_t cmd, uint8_t status, uint32_t value) {
  uint8_t d[8] = {BL_ACK, cmd, status, 0};
  put32(d + 4, value);
  canSend(BL_ID_BOOT, d, 8);
}

// ---------- app record ----------
static const AppRecord* record(void) { return (const AppRecord*)BL_RECORD_ADDR; }

static int appValid(void) {
  const AppRecord* r = record();
  if (r->magic != BL_RECORD_MAGIC || r->check != ~BL_RECORD_MAGIC) return 0;
  if (r->size < 8 || r->size > BL_APP_END - BL_APP_ADDR || (r->size & 7)) return 0;
  uint32_t sp = *(const uint32_t*)BL_APP_ADDR;
  if (sp < 0x20000000u || sp > 0x20020000u) return 0;
  return crcWords((const uint8_t*)BL_APP_ADDR, r->size) == r->crc;
}

static int appOk;   // appValid() at boot, and again after END

static void hello(int inUpdate) {
  uint8_t d[8] = {BL_HELLO, BL_VERSION, (uint8_t)appOk, (uint8_t)inUpdate};
  put32(d + 4, record()->magic == BL_RECORD_MAGIC ? record()->size : 0);
  canSend(BL_ID_BOOT, d, 8);
}

// ---------- flash ----------
static void flashUnlock(void) {
  if (FLASH->CR & FLASH_CR_LOCK) {
    FLASH->KEYR = 0x45670123u;
    FLASH->KEYR = 0xCDEF89ABu;
  }
}

static int flashWait(void) {
  while (FLASH->SR & FLASH_SR_BSY) {}
  uint32_t err = FLASH->SR & (FLASH_SR_SOP | FLASH_SR_WRPERR | FLASH_SR_PGAERR | FLASH_SR_PGPERR | FLASH_SR_PGSERR);
  FLASH->SR = err | FLASH_SR_EOP;
  return err == 0;
}

static int eraseSector(uint32_t n) {
  flashWait();
  FLASH->CR = FLASH_CR_PSIZE_1 | FLASH_CR_SER | (n << FLASH_CR_SNB_Pos);
  FLASH->CR |= FLASH_CR_STRT;
  int ok = flashWait();
  FLASH->CR = 0;
  return ok;
}

static int writeWords(uint32_t addr, const uint8_t* p, uint32_t len) {
  for (uint32_t i = 0; i < len; i += 4) {
    uint32_t w = get32(p + i);
    FLASH->CR = FLASH_CR_PSIZE_1 | FLASH_CR_PG;
    *(volatile uint32_t*)(addr + i) = w;
    int ok = flashWait();
    FLASH->CR = 0;
    if (!ok || *(volatile uint32_t*)(addr + i) != w) return 0;
  }
  return 1;
}

// Sector start addresses from sector 2 (the app) up to the settings at sector 10.
static const uint32_t SECTOR_START[] = {0x08008000u, 0x0800C000u, 0x08010000u, 0x08020000u, 0x08040000u,
                                        0x08060000u, 0x08080000u, 0x080A0000u, 0x080C0000u};

static int eraseApp(uint32_t size) {
  for (uint32_t i = 0; i < 8; i++) {
    if (SECTOR_START[i] >= BL_APP_ADDR + size) break;
    if (!eraseSector(2 + i)) return 0;
  }
  return 1;
}

// ---------- update commands ----------
static void handle(uint32_t id, const uint8_t* d, uint32_t len) {
  if (id == BL_ID_DATA) {
    if (blockHave + len <= blockLen) {
      for (uint32_t i = 0; i < len; i++) block[blockHave + i] = d[i];
      blockHave += len;
    }
    return;
  }
  if (id != BL_ID_HOST || len < 1) return;
  switch (d[0]) {
    case BL_PING:
      hello(1);
      break;
    case BL_BEGIN: {
      uint32_t size = get32(d + 1);
      if (size == 0 || (size & 7) || size > BL_APP_END - BL_APP_ADDR) { ack(BL_BEGIN, BL_BAD_ARG, 0); break; }
      flashUnlock();
      begun = 0;
      appOk = 0;
      if (!eraseSector(1) || !eraseApp(size)) { ack(BL_BEGIN, BL_ERASE_FAILED, 0); break; }
      imageSize = size;
      nextOffset = 0;
      begun = 1;
      ack(BL_BEGIN, BL_OK, 0);
      break;
    }
    case BL_BLOCK:
      blockOffset = get32(d + 1);
      blockLen = (uint32_t)d[5] | ((uint32_t)d[6] << 8);
      if (blockLen > BL_BLOCK_MAX || (blockLen & 7)) blockLen = 0;
      blockHave = 0;
      break;
    case BL_BLOCK_END: {
      if (!begun) { ack(BL_BLOCK_END, BL_NOT_BEGUN, 0); break; }
      if (blockLen == 0 || blockHave != blockLen || blockOffset + blockLen > imageSize) {
        ack(BL_BLOCK_END, BL_BAD_ARG, nextOffset);
        break;
      }
      if (crcWords(block, blockLen) != get32(d + 1)) { ack(BL_BLOCK_END, BL_CRC_FAILED, nextOffset); break; }
      if (blockOffset + blockLen == nextOffset) {
        // our last ACK got lost and the host sent the block again: fine if it's what we wrote
        const uint8_t* f = (const uint8_t*)(BL_APP_ADDR + blockOffset);
        int same = 1;
        for (uint32_t i = 0; i < blockLen; i++) same &= f[i] == block[i];
        ack(BL_BLOCK_END, same ? BL_OK : BL_WRONG_OFFSET, nextOffset);
        break;
      }
      if (blockOffset != nextOffset) { ack(BL_BLOCK_END, BL_WRONG_OFFSET, nextOffset); break; }
      if (!writeWords(BL_APP_ADDR + blockOffset, block, blockLen)) { ack(BL_BLOCK_END, BL_WRITE_FAILED, nextOffset); break; }
      nextOffset += blockLen;
      ack(BL_BLOCK_END, BL_OK, nextOffset);
      break;
    }
    case BL_END: {
      if (!begun || nextOffset != imageSize) { ack(BL_END, BL_NOT_BEGUN, nextOffset); break; }
      uint32_t crc = crcWords((const uint8_t*)BL_APP_ADDR, imageSize);
      if (crc != get32(d + 1)) { ack(BL_END, BL_CRC_FAILED, crc); break; }
      uint8_t r[16];
      put32(r, BL_RECORD_MAGIC);
      put32(r + 4, imageSize);
      put32(r + 8, crc);
      put32(r + 12, ~BL_RECORD_MAGIC);
      if (!writeWords(BL_RECORD_ADDR, r, 16)) { ack(BL_END, BL_WRITE_FAILED, 0); break; }
      begun = 0;
      appOk = appValid();
      ack(BL_END, appOk ? BL_OK : BL_WRITE_FAILED, crc);
      break;
    }
    case BL_RUN:
      ack(BL_RUN, BL_OK, 0);
      for (uint32_t t0 = ms; ms - t0 < 5;) tick();
      NVIC_SystemReset();
      break;
    default:
      break;
  }
}

static void startApp(void) {
  // put everything we touched back to its reset state before ODrive starts
  CAN1->MCR = CAN_MCR_RESET;
  RCC->APB1RSTR |= RCC_APB1RSTR_CAN1RST;
  RCC->APB1RSTR &= ~RCC_APB1RSTR_CAN1RST;
  RCC->AHB1RSTR |= RCC_AHB1RSTR_GPIOBRST | RCC_AHB1RSTR_CRCRST;
  RCC->AHB1RSTR &= ~(RCC_AHB1RSTR_GPIOBRST | RCC_AHB1RSTR_CRCRST);
  RCC->APB1ENR = 0;
  RCC->AHB1ENR = 0x00100000u;   // reset value (CCM data RAM clock)
  SysTick->CTRL = 0;
  SysTick->VAL = 0;
  FLASH->CR |= FLASH_CR_LOCK;
  const uint32_t* vec = (const uint32_t*)BL_APP_ADDR;
  SCB->VTOR = BL_APP_ADDR;
  __set_MSP(vec[0]);
  ((void (*)(void))vec[1])();
}

int main(void) {
  RCC->AHB1ENR |= RCC_AHB1ENR_CRCEN;
  SysTick->LOAD = 16000 - 1;
  SysTick->VAL = 0;
  SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;
  canInit();
  appOk = appValid();

  hello(0);
  int stay = 0;
  uint32_t id, len;
  uint8_t d[8];
  while (ms < BL_LISTEN_MS) {
    tick();
    if (canReceive(&id, d, &len) && id == BL_ID_HOST) {
      stay = 1;
      handle(id, d, len);
      break;
    }
  }
  if (!stay && appOk) startApp();

  hello(1);
  uint32_t lastHello = ms;
  for (;;) {
    tick();
    if (canReceive(&id, d, &len)) handle(id, d, len);
    if (!begun && ms - lastHello > 1000) {   // waiting with no (valid) app: say so now and then
      hello(1);
      lastHello = ms;
    }
  }
}

// ---------- startup ----------
extern uint32_t _sidata, _sdata, _edata, _sbss, _ebss, _estack;

void Reset_Handler(void) {
  uint32_t* s = &_sidata;
  for (uint32_t* p = &_sdata; p < &_edata;) *p++ = *s++;
  for (uint32_t* p = &_sbss; p < &_ebss;) *p++ = 0;
  main();
  for (;;) {}
}

void Default_Handler(void) {
  for (;;) {}
}

__attribute__((section(".isr_vector"), used)) const void* const vectors[16] = {
    &_estack, (void*)Reset_Handler, (void*)Default_Handler, (void*)Default_Handler, (void*)Default_Handler,
    (void*)Default_Handler, (void*)Default_Handler, 0, 0, 0, 0, (void*)Default_Handler, (void*)Default_Handler,
    0, (void*)Default_Handler, (void*)Default_Handler,
};
