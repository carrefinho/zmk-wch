/*
 * SPDX-License-Identifier: MIT
 *
 * AES-CCM for Bluetooth LE data PDUs (Core, Vol 6 Part E): 13-byte nonce, one
 * byte of associated data, 4-byte MIC, up to 251 bytes of payload.
 *
 * The block cipher is split in two so that the CPU can work while the hardware
 * does. Whoever includes this file defines, before including it:
 *
 *   static void v208_ccm_aes_start(const uint32_t key[4], const uint32_t in[4]);
 *   static int  v208_ccm_aes_finish(uint32_t out[4]);     0, or nonzero on error
 *
 * Blocks are little-endian words of the FIPS-197 byte order. Payload pointers
 * must be 2-byte aligned (they follow a 2-byte header in a 4-byte aligned
 * buffer). The host must be little-endian.
 */
#ifndef V208_CCM_H
#define V208_CCM_H

#include <stdint.h>

#define V208_CCM_INLINE static inline __attribute__((always_inline))
#define V208_CCM_MIC_LEN 4u
#define V208_CCM_MAX_LEN 251u
/* S0 for the MIC, then one block for every 16 bytes of payload. */
#define V208_CCM_KS_BLOCKS (1u + (V208_CCM_MAX_LEN + 15u) / 16u)

struct v208_ccm {
	uint32_t key[4];
	/* A counter block with its flags byte and its counter left at zero. */
	uint32_t nonce[4];
};

typedef uint16_t __attribute__((may_alias)) v208_ccm_u16;

V208_CCM_INLINE uint32_t v208_ccm_rd32(const uint8_t *p)
{
	const v208_ccm_u16 *h = (const void *)p;

	return h[0] | (uint32_t)h[1] << 16;
}

V208_CCM_INLINE void v208_ccm_wr32(uint8_t *p, uint32_t v)
{
	v208_ccm_u16 *h = (void *)p;

	h[0] = (uint16_t)v;
	h[1] = (uint16_t)(v >> 16);
}

V208_CCM_INLINE uint32_t v208_ccm_bytes32(const uint8_t *p)
{
	return p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

V208_CCM_INLINE void v208_ccm_set_key(struct v208_ccm *c, const uint8_t key[16])
{
	c->key[0] = v208_ccm_bytes32(key);
	c->key[1] = v208_ccm_bytes32(key + 4);
	c->key[2] = v208_ccm_bytes32(key + 8);
	c->key[3] = v208_ccm_bytes32(key + 12);
}

/* Nonce bytes 5-12. */
V208_CCM_INLINE void v208_ccm_set_iv(struct v208_ccm *c, const uint8_t iv[8])
{
	c->nonce[1] = (c->nonce[1] & 0xffffu) | (uint32_t)iv[0] << 16 | (uint32_t)iv[1] << 24;
	c->nonce[2] = v208_ccm_bytes32(iv + 2);
	c->nonce[3] = iv[6] | (uint32_t)iv[7] << 8;
}

/* Nonce bytes 0-4: 39-bit packet counter, direction bit on top. */
V208_CCM_INLINE void v208_ccm_set_counter(struct v208_ccm *c, uint64_t counter, uint8_t dir)
{
	uint32_t lo = (uint32_t)counter;
	uint32_t hi = ((uint32_t)(counter >> 32) & 0x7fu) | (dir ? 0x80u : 0u);

	c->nonce[0] = lo << 8;
	c->nonce[1] = (c->nonce[1] & 0xffff0000u) | lo >> 24 | hi << 8;
}

/* A_i when flags is 1 and last is i; B_0 when flags is 0x49 and last is the length. */
V208_CCM_INLINE void v208_ccm_start_nonce(const struct v208_ccm *c, uint32_t flags, uint32_t last)
{
	uint32_t b[4];

	b[0] = c->nonce[0] | flags;
	b[1] = c->nonce[1];
	b[2] = c->nonce[2];
	b[3] = c->nonce[3] | last << 24;
	v208_ccm_aes_start(c->key, b);
}

/* Load up to 16 bytes, zero padded. */
V208_CCM_INLINE void v208_ccm_load(uint32_t w[4], const uint8_t *p, uint32_t n)
{
	uint32_t t[4], i;

	if (n >= 16u) {
		w[0] = v208_ccm_rd32(p);
		w[1] = v208_ccm_rd32(p + 4);
		w[2] = v208_ccm_rd32(p + 8);
		w[3] = v208_ccm_rd32(p + 12);
		return;
	}
	/* Indexed separately, so that w itself can stay in registers. */
	t[0] = t[1] = t[2] = t[3] = 0;
	for (i = 0; i < n; i++) {
		t[i >> 2] |= (uint32_t)p[i] << (8u * (i & 3u));
	}
	w[0] = t[0];
	w[1] = t[1];
	w[2] = t[2];
	w[3] = t[3];
}

/* Store up to 16 bytes and zero the rest of the block, as the MAC wants it. */
V208_CCM_INLINE void v208_ccm_store(uint8_t *p, uint32_t w[4], uint32_t n)
{
	uint32_t t[4], i;

	if (n >= 16u) {
		v208_ccm_wr32(p, w[0]);
		v208_ccm_wr32(p + 4, w[1]);
		v208_ccm_wr32(p + 8, w[2]);
		v208_ccm_wr32(p + 12, w[3]);
		return;
	}
	t[0] = w[0];
	t[1] = w[1];
	t[2] = w[2];
	t[3] = w[3];
	for (i = 0; i < n; i++) {
		p[i] = (uint8_t)(t[i >> 2] >> (8u * (i & 3u)));
	}
	for (; i < 16u; i++) {
		t[i >> 2] &= ~(0xffu << (8u * (i & 3u)));
	}
	w[0] = t[0];
	w[1] = t[1];
	w[2] = t[2];
	w[3] = t[3];
}

V208_CCM_INLINE void v208_ccm_xor(uint32_t d[4], const uint32_t s[4])
{
	d[0] ^= s[0];
	d[1] ^= s[1];
	d[2] ^= s[2];
	d[3] ^= s[3];
}

/*
 * Encrypt n bytes (1 to 251) in place and append the MIC. hdr is the first
 * header byte, already masked. Returns nonzero if the block cipher failed; the
 * buffer must then not be sent.
 */
V208_CCM_INLINE int v208_ccm_encrypt(const struct v208_ccm *c, uint8_t hdr, uint8_t *p, uint32_t n)
{
	uint32_t x[4], ks[4], w[4], s0;
	uint32_t i = 1, take;
	int err;

	v208_ccm_start_nonce(c, 0x49u, n);
	err = v208_ccm_aes_finish(x);
	x[0] ^= 0x0100u | (uint32_t)hdr << 16;
	v208_ccm_aes_start(c->key, x);
	err |= v208_ccm_aes_finish(x);
	v208_ccm_start_nonce(c, 1u, 0u);
	err |= v208_ccm_aes_finish(ks);
	s0 = ks[0];

	while (n) {
		take = n < 16u ? n : 16u;
		v208_ccm_start_nonce(c, 1u, i++);
		v208_ccm_load(w, p, take);
		v208_ccm_xor(x, w);
		err |= v208_ccm_aes_finish(ks);
		v208_ccm_aes_start(c->key, x);
		v208_ccm_xor(w, ks);
		v208_ccm_store(p, w, take);
		err |= v208_ccm_aes_finish(x);
		p += take;
		n -= take;
	}

	x[0] ^= s0;
	/* p is odd if the payload length was. */
	p[0] = (uint8_t)x[0];
	p[1] = (uint8_t)(x[0] >> 8);
	p[2] = (uint8_t)(x[0] >> 16);
	p[3] = (uint8_t)(x[0] >> 24);
	return err;
}

/* Work that can be done before the payload is there: the keystream for n bytes. */
V208_CCM_INLINE int v208_ccm_keystream(const struct v208_ccm *c, uint32_t ks[][4], uint32_t n)
{
	uint32_t i, blocks = 1u + (n + 15u) / 16u;
	int err = 0;

	for (i = 0; i < blocks; i++) {
		v208_ccm_start_nonce(c, 1u, i);
		err |= v208_ccm_aes_finish(ks[i]);
	}
	return err;
}

/*
 * Decrypt n bytes (1 to 251, without the MIC that follows them) in place, with
 * the keystream from above. Returns 0 only if the MIC is right.
 */
V208_CCM_INLINE int v208_ccm_decrypt(const struct v208_ccm *c, uint32_t ks[][4], uint8_t hdr,
				     uint8_t *p, uint32_t n)
{
	uint32_t x[4], w[4], mic;
	uint32_t i = 1, take;
	int err;

	mic = v208_ccm_bytes32(p + n) ^ ks[0][0];

	v208_ccm_start_nonce(c, 0x49u, n);
	err = v208_ccm_aes_finish(x);
	x[0] ^= 0x0100u | (uint32_t)hdr << 16;
	v208_ccm_aes_start(c->key, x);

	while (n) {
		/* The MAC of the block before is still being worked out here. */
		take = n < 16u ? n : 16u;
		v208_ccm_load(w, p, take);
		v208_ccm_xor(w, ks[i++]);
		v208_ccm_store(p, w, take);
		p += take;
		n -= take;
		err |= v208_ccm_aes_finish(x);
		v208_ccm_xor(x, w);
		v208_ccm_aes_start(c->key, x);
	}
	err |= v208_ccm_aes_finish(x);

	return err | (x[0] != mic);
}

#endif
