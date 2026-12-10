/* SPDX-License-Identifier: GPL-2.0 */
/*
 * FocalTech FTE7001 (FT9769 MCU + FT9391 sensor) protocol helpers for the
 * gaokun3 fingerprint transport.
 *
 * The FT9769 MCU speaks framed SPI messages over QSEE_SPI_DEVICE_22 (mode 1):
 *   0x02 <len_be16 = 1 + payload_len> <cmd/status> <payload...> <bcc>
 * where bcc is the XOR of <len_be16>, <cmd/status>, and <payload>.
 *
 * Image captures are triggered autonomously by the STM32 MCU on finger down
 * and stored in SRAM encrypted with AES-128-CBC (196 rows x 40 cols LE16,
 * 15680 bytes).
 */
#ifndef _GAOKUN3_FPCMD_FOCALTECH_H
#define _GAOKUN3_FPCMD_FOCALTECH_H

#include <crypto/aes.h>
#include <linux/errno.h>
#include <linux/string.h>
#include <linux/types.h>
#include <linux/unaligned.h>

#define FT_TA_CMD_SPI_READ	0x8020
#define FT_TA_CMD_SPI_WRITE	0x8021
#define FT_TA_CMD_SPI_MODE	0x8023

#define FT_FRAME_START		0x02
#define FT_FRAME_OVERHEAD	5
#define FT_STATUS_OK		0x04

#define FT_CMD_WAKE_PING	0x3a
#define FT_CMD_READ_INFO	0x88
#define FT_CMD_READ_SRAM	0x8b

#define FT_INFO_CLEAR_STATUS	0x1c
#define FT_INFO_FINGER_READY	0x1d

#define FT_IMG_WIDTH		40
#define FT_IMG_HEIGHT		196
#define FT_IMG_PIXELS		(FT_IMG_WIDTH * FT_IMG_HEIGHT)
#define FT_IMG_BYTES		(FT_IMG_PIXELS * sizeof(u16))
#define FT_IMG_FRAME_LEN	(FT_IMG_BYTES + FT_FRAME_OVERHEAD)

static inline u8 ft_bcc(const u8 *data, size_t len)
{
	u8 v = 0;
	size_t i;

	for (i = 0; i < len; i++)
		v ^= data[i];
	return v;
}

static inline int ft_build_frame(u8 *out, size_t cap, u8 cmd,
				 const u8 *payload, size_t len)
{
	size_t body_len = 1 + len;
	size_t total = FT_FRAME_OVERHEAD + len;

	if (len > U16_MAX - 1 || total > cap)
		return -EMSGSIZE;

	out[0] = FT_FRAME_START;
	put_unaligned_be16(body_len, out + 1);
	out[3] = cmd;
	if (len)
		memcpy(out + 4, payload, len);
	out[3 + body_len] = ft_bcc(out + 1, 2 + body_len);

	return total;
}

static inline int ft_parse_frame(const u8 *raw, size_t raw_len,
				 u8 *status, const u8 **data, size_t *data_len)
{
	u16 plen;

	if (raw_len < FT_FRAME_OVERHEAD || raw[0] != FT_FRAME_START)
		return -EPROTO;

	plen = get_unaligned_be16(raw + 1);
	if (!plen || 3 + (size_t)plen + 1 > raw_len)
		return -EPROTO;

	if (ft_bcc(raw + 1, 2 + (size_t)plen) != raw[3 + plen])
		return -EBADMSG;

	*status = raw[3];
	*data = raw + 4;
	*data_len = plen - 1;
	return 0;
}

static inline int ft_decrypt_image(const u8 *enc, size_t enc_len,
				   u16 *out_pixels)
{
	static const u8 ft_aes_key[AES_KEYSIZE_128] = {
		0xeb, 0x4a, 0xa0, 0x13, 0x68, 0xd8, 0x46, 0x47,
		0x0d, 0x2b, 0xae, 0xe3, 0x9d, 0x02, 0x0f, 0xdf,
	};
	static const u8 ft_aes_iv[AES_BLOCK_SIZE] = {
		0xd5, 0xaa, 0x36, 0xa5, 0x4b, 0x7b, 0x18, 0x35,
		0xf2, 0x37, 0xd3, 0xf0, 0xc5, 0x45, 0x49, 0xbb,
	};
	struct aes_key key;
	u8 iv[AES_BLOCK_SIZE];
	u8 block[AES_BLOCK_SIZE];
	u8 *dst = (u8 *)out_pixels;
	size_t off, i;
	int ret;

	if (enc_len != FT_IMG_BYTES || (enc_len % AES_BLOCK_SIZE))
		return -EPROTO;

	ret = aes_preparekey(&key, ft_aes_key, sizeof(ft_aes_key));
	if (ret)
		return ret;

	memcpy(iv, ft_aes_iv, sizeof(iv));
	for (off = 0; off < enc_len; off += AES_BLOCK_SIZE) {
		aes_decrypt(&key, block, enc + off);
		for (i = 0; i < AES_BLOCK_SIZE; i++)
			dst[off + i] = block[i] ^ iv[i];
		memcpy(iv, enc + off, AES_BLOCK_SIZE);
	}

	/* Fix the hardware pixel-0 spike by mirroring its neighbor. */
	out_pixels[0] = out_pixels[1];

	memzero_explicit(block, sizeof(block));
	memzero_explicit(iv, sizeof(iv));
	memzero_explicit(&key, sizeof(key));
	return 0;
}

#endif
