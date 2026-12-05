#pragma once
// ODESC CAN bootloader protocol (shared by odesc_bootloader/ and hub_s3/; keep both copies identical).
//
// Standard 11-bit IDs, 1 Mbit/s. They don't collide with ODrive CANSimple node 0 (0x000-0x01F).
//   BL_ID_HOST  hub -> bootloader commands: byte 0 = command
//   BL_ID_DATA  hub -> bootloader raw block data, 8 bytes per frame
//   BL_ID_BOOT  bootloader -> hub: HELLO or ACK
//
// After every reset the bootloader sends HELLO and listens BL_LISTEN_MS for any host command (BL_STAY);
// without one it starts ODrive if the app record and its CRC are valid, else it stays.
// Update: BEGIN(size) erases -> for each block: BLOCK(offset, len) + len/8 DATA frames + BLOCK_END(crc)
// -> END(crc of the whole image) writes the app record -> RUN resets into the new app.
// CRC = the STM32 CRC unit: CRC-32 poly 0x04C11DB7, init 0xFFFFFFFF, no reflection, fed 32-bit
// little-endian words. Image size and block lengths are multiples of 8 (pad with 0xFF).

#define BL_ID_HOST 0x7E0
#define BL_ID_BOOT 0x7E1
#define BL_ID_DATA 0x7E2

#define BL_VERSION 1
#define BL_LISTEN_MS 150
#define BL_BLOCK_MAX 256

#define BL_APP_ADDR 0x08008000u
#define BL_APP_END 0x080C0000u     // ODrive's settings live in sectors 10/11 from here
#define BL_RECORD_ADDR 0x08004000u // sector 1
#define BL_RECORD_MAGIC 0x0DE5C0DEu

// host -> bootloader (byte 0)
#define BL_STAY 0x10       // stay in the bootloader
#define BL_BEGIN 0x11      // u32 size: erase the app and its record
#define BL_BLOCK 0x12      // u32 offset, u16 len
#define BL_BLOCK_END 0x13  // u32 crc of the block: check and write it
#define BL_END 0x14        // u32 crc of the whole image: check it and write the app record
#define BL_RUN 0x15        // reset into the app
#define BL_PING 0x16       // answer with HELLO

// bootloader -> host (byte 0)
#define BL_HELLO 0x01      // u8 version, u8 app valid, u8 in update, u32 app size
#define BL_ACK 0x02        // u8 command, u8 status, u8 0, u32 value (BLOCK_END: next offset wanted)

#define BL_OK 0
#define BL_BAD_ARG 1
#define BL_ERASE_FAILED 2
#define BL_WRITE_FAILED 3
#define BL_CRC_FAILED 4
#define BL_WRONG_OFFSET 5
#define BL_NOT_BEGUN 6
