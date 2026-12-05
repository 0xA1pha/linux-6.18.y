// SPDX-License-Identifier: GPL-2.0-only
/* MStar MSO9385 SHA-256 command-FIFO interface. */
#include <crypto/internal/hash.h>
#include <crypto/sha2.h>
#include <linux/bitops.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/refcount.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/swab.h>
#include <linux/unaligned.h>

#define MSO9385_CONTROL		0x008
#define MSO9385_EXCEPTION	0x014
#define MSO9385_HASH_REPORT	0x02c
#define MSO9385_HASH_DATA	0x034
#define MSO9385_CLOCK		0x0bc
#define MSO9385_FIFO_FREE	0x100
#define MSO9385_FIFO_DATA	0x104

#define MSO9385_RESET		BIT(0)
#define MSO9385_REPORT_VALID	BIT(31)
#define MSO9385_CLOCK_MASK	0x0f010000
#define MSO9385_CLOCK_VALUE	0x04010000
#define MSO9385_FIFO_WORDS	128
#define MSO9385_TIMEOUT_US	1000

/* HAL_CIPHER_Hash_Start: SHA-256, inline data/report, software padding. */
#define MSO9385_HASH_FIRST	0x32300295
#define MSO9385_HASH_CHAIN	0x32b0029d
#define MSO9385_HASH_CAVID	0x000f0000
#define MSO9385_FIRST_WORDS	21
#define MSO9385_CHAIN_WORDS	29

struct mso9385_sha {
	void __iomem *base;
	spinlock_t lock;
	struct shash_alg alg;
	refcount_t refs;
	u32 saved_clock;
	bool online;
	bool faulted;
	bool alg_destroyed;
};

static void mso9385_sha_put(struct mso9385_sha *sha)
{
	if (refcount_dec_and_test(&sha->refs))
		kfree(sha);
}

static void mso9385_sha_destroy(struct crypto_alg *alg)
{
	struct shash_alg *shash = container_of(alg, struct shash_alg, base);
	struct mso9385_sha *sha = container_of(shash, struct mso9385_sha, alg);

	WRITE_ONCE(sha->alg_destroyed, true);
	mso9385_sha_put(sha);
}

static void mso9385_sha_clock_restore(struct mso9385_sha *sha)
{
	u32 value = readl(sha->base + MSO9385_CLOCK);

	value &= ~MSO9385_CLOCK_MASK;
	value |= sha->saved_clock;
	writel(value, sha->base + MSO9385_CLOCK);
}

static int mso9385_sha_compress(struct mso9385_sha *sha,
			      struct crypto_sha256_state *state,
			      const u8 *data)
{
	unsigned int words = state->count ? MSO9385_CHAIN_WORDS :
					   MSO9385_FIRST_WORDS;
	unsigned long flags;
	u32 report, free;
	u16 id;
	int i, ret;

	/* shash may run in atomic context; release the lock after each block. */
	spin_lock_irqsave(&sha->lock, flags);
	if (!sha->online) {
		ret = -ENODEV;
		goto unlock;
	}
	if (sha->faulted || readl(sha->base + MSO9385_EXCEPTION)) {
		ret = -EIO;
		goto unlock;
	}
	free = readl(sha->base + MSO9385_FIFO_FREE);
	if (free != MSO9385_FIFO_WORDS) {
		ret = -EBUSY;
		goto unlock;
	}

	id = readl(sha->base + MSO9385_HASH_REPORT) + 1;
	writel(state->count ? MSO9385_HASH_CHAIN : MSO9385_HASH_FIRST,
	       sha->base + MSO9385_FIFO_DATA);
	writel(MSO9385_HASH_CAVID | id, sha->base + MSO9385_FIFO_DATA);
	writel(0, sha->base + MSO9385_FIFO_DATA);
	writel(SHA256_BLOCK_SIZE, sha->base + MSO9385_FIFO_DATA);
	/* Padding is disabled: the software's 64-bit count supplies the length. */
	writel((u32)(state->count / sizeof(u32)),
	       sha->base + MSO9385_FIFO_DATA);
	if (state->count)
		for (i = 0; i < SHA256_STATE_WORDS; i++)
			writel(state->state[i], sha->base + MSO9385_FIFO_DATA);
	for (i = 0; i < SHA256_BLOCK_SIZE; i += sizeof(u32))
		writel(get_unaligned_be32(data + i),
		       sha->base + MSO9385_FIFO_DATA);
	writel(free - words, sha->base + MSO9385_FIFO_FREE);

	ret = readl_poll_timeout_atomic(sha->base + MSO9385_HASH_REPORT,
				       report, (u16)report == id,
				       1, MSO9385_TIMEOUT_US);
	if (ret)
		goto fault;
	if (!(report & MSO9385_REPORT_VALID) ||
	    readl(sha->base + MSO9385_EXCEPTION)) {
		ret = -EIO;
		goto fault;
	}
	ret = readl_poll_timeout_atomic(sha->base + MSO9385_FIFO_FREE, free,
				       free == MSO9385_FIFO_WORDS,
				       1, MSO9385_TIMEOUT_US);
	if (ret)
		goto fault;
	for (i = 0; i < SHA256_STATE_WORDS; i++)
		state->state[i] = swab32(readl(sha->base + MSO9385_HASH_DATA +
					     i * sizeof(u32)));
	goto unlock;

fault:
	/* Stop only our inline command; never change host/security/key policy. */
	sha->faulted = true;
	report = readl(sha->base + MSO9385_CONTROL);
	writel(report | MSO9385_RESET, sha->base + MSO9385_CONTROL);
	writel(report & ~MSO9385_RESET, sha->base + MSO9385_CONTROL);
unlock:
	spin_unlock_irqrestore(&sha->lock, flags);
	return ret;
}

static struct mso9385_sha *mso9385_sha_device(struct shash_desc *desc)
{
	return container_of(crypto_shash_alg(desc->tfm), struct mso9385_sha, alg);
}

static int mso9385_sha_init(struct shash_desc *desc)
{
	sha256_block_init(shash_desc_ctx(desc));
	return 0;
}

static int mso9385_sha_update(struct shash_desc *desc, const u8 *data,
			    unsigned int len)
{
	struct crypto_sha256_state *state = shash_desc_ctx(desc);
	struct mso9385_sha *sha = mso9385_sha_device(desc);
	int ret;

	if (len > (U64_MAX >> 3) - state->count)
		return -EOVERFLOW;
	while (len >= SHA256_BLOCK_SIZE) {
		ret = mso9385_sha_compress(sha, state, data);
		if (ret)
			return ret;
		state->count += SHA256_BLOCK_SIZE;
		data += SHA256_BLOCK_SIZE;
		len -= SHA256_BLOCK_SIZE;
	}
	/* CRYPTO_AHASH_ALG_BLOCK_ONLY keeps the remaining bytes in the core. */
	return len;
}

static int mso9385_sha_finup(struct shash_desc *desc, const u8 *data,
			   unsigned int len, u8 *out)
{
	struct crypto_sha256_state *state = shash_desc_ctx(desc);
	struct mso9385_sha *sha = mso9385_sha_device(desc);
	u8 block[SHA256_BLOCK_SIZE] = {};
	u64 bits;
	int i, ret;

	if (len > (U64_MAX >> 3) - state->count)
		return -EOVERFLOW;
	bits = (state->count + len) * 8;
	memcpy(block, data, len);
	block[len] = 0x80;
	if (len >= SHA256_BLOCK_SIZE - sizeof(bits)) {
		ret = mso9385_sha_compress(sha, state, block);
		if (ret)
			goto out;
		state->count += SHA256_BLOCK_SIZE;
		memset(block, 0, sizeof(block));
	}
	put_unaligned_be64(bits, block + SHA256_BLOCK_SIZE - sizeof(bits));
	ret = mso9385_sha_compress(sha, state, block);
	if (!ret)
		for (i = 0; i < SHA256_STATE_WORDS; i++)
			put_unaligned_be32(state->state[i], out + i * sizeof(u32));
out:
	memzero_explicit(block, sizeof(block));
	return ret;
}

static const struct shash_alg mso9385_sha_alg = {
	.init = mso9385_sha_init,
	.update = mso9385_sha_update,
	.finup = mso9385_sha_finup,
	.descsize = sizeof(struct crypto_sha256_state),
	.digestsize = SHA256_DIGEST_SIZE,
	.base = {
		.cra_name = "sha256",
		.cra_driver_name = "sha256-mso9385",
		.cra_priority = 200,
		.cra_flags = CRYPTO_AHASH_ALG_BLOCK_ONLY,
		.cra_blocksize = SHA256_BLOCK_SIZE,
		.cra_destroy = mso9385_sha_destroy,
		.cra_module = THIS_MODULE,
	},
};

static int mso9385_sha_probe(struct platform_device *pdev)
{
	struct mso9385_sha *sha;
	u32 clock;
	int ret;

	sha = kzalloc(sizeof(*sha), GFP_KERNEL);
	if (!sha)
		return -ENOMEM;
	sha->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(sha->base)) {
		ret = PTR_ERR(sha->base);
		goto free;
	}
	/* Admit an idle, non-secure interface without writing access policy. */
	if (readl(sha->base + MSO9385_CONTROL) ||
	    readl(sha->base + MSO9385_EXCEPTION) ||
	    readl(sha->base + MSO9385_FIFO_FREE) != MSO9385_FIFO_WORDS) {
		ret = -EBUSY;
		goto free;
	}

	spin_lock_init(&sha->lock);
	clock = readl(sha->base + MSO9385_CLOCK);
	sha->saved_clock = clock & MSO9385_CLOCK_MASK;
	if (sha->saved_clock != MSO9385_CLOCK_VALUE) {
		/* _HAL_CIPHER_SetClock's local SHA/cipher clock sequence. */
		clock &= 0xf0ffffff;
		writel(clock | 0x04000000, sha->base + MSO9385_CLOCK);
		writel(clock | MSO9385_CLOCK_VALUE, sha->base + MSO9385_CLOCK);
	}
	sha->online = true;
	sha->alg = mso9385_sha_alg;
	/* One platform reference and one algorithm/transform reference. */
	refcount_set(&sha->refs, 2);
	ret = crypto_register_shash(&sha->alg);
	if (ret) {
		sha->online = false;
		mso9385_sha_clock_restore(sha);
		/* Preparation failures precede the crypto core's reference setup. */
		if (!READ_ONCE(sha->alg_destroyed))
			mso9385_sha_put(sha);
		mso9385_sha_put(sha);
		return ret;
	}
	platform_set_drvdata(pdev, sha);
	return 0;

free:
	kfree(sha);
	return ret;
}

static void mso9385_sha_remove(struct platform_device *pdev)
{
	struct mso9385_sha *sha = platform_get_drvdata(pdev);
	unsigned long flags;

	spin_lock_irqsave(&sha->lock, flags);
	sha->online = false;
	mso9385_sha_clock_restore(sha);
	spin_unlock_irqrestore(&sha->lock, flags);
	crypto_unregister_shash(&sha->alg);
	/* Existing transforms retain the offline state, not the MMIO mapping. */
	mso9385_sha_put(sha);
}

static const struct of_device_id mso9385_sha_of_match[] = {
	{ .compatible = "mstar,mso9385-sha" },
	{ }
};
MODULE_DEVICE_TABLE(of, mso9385_sha_of_match);

static struct platform_driver mso9385_sha_driver = {
	.probe = mso9385_sha_probe,
	.remove = mso9385_sha_remove,
	.driver = {
		.name = "mso9385-sha",
		.of_match_table = mso9385_sha_of_match,
	},
};
module_platform_driver(mso9385_sha_driver);

MODULE_DESCRIPTION("MStar MSO9385 register-interface SHA-256 accelerator");
MODULE_LICENSE("GPL");
