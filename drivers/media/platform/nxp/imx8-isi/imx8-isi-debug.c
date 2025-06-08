// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright 2019-2020 NXP
 */

#include <linux/debugfs.h>
#include <linux/device.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/pm_runtime.h>
#include <linux/seq_file.h>
#include <linux/types.h>

#include "imx8-isi-core.h"
#include "imx8-isi-regs.h"

static inline u32 mxc_isi_read(struct mxc_isi_pipe *pipe, u32 reg)
{
	return readl(pipe->regs + reg);
}

static int mxc_isi_debug_dump_regs_show(struct seq_file *m, void *p)
{
#define MXC_ISI_DEBUG_REG(name)		{ name, #name }
	struct debug_regs {
		u32 offset;
		const char * const name;
	};
	static const struct debug_regs registers[] = {
		MXC_ISI_DEBUG_REG(CHNL_CTRL),
		MXC_ISI_DEBUG_REG(CHNL_IMG_CTRL),
		MXC_ISI_DEBUG_REG(CHNL_OUT_BUF_CTRL),
		MXC_ISI_DEBUG_REG(CHNL_IMG_CFG),
		MXC_ISI_DEBUG_REG(CHNL_IER),
		MXC_ISI_DEBUG_REG(CHNL_STS),
		MXC_ISI_DEBUG_REG(CHNL_SCALE_FACTOR),
		MXC_ISI_DEBUG_REG(CHNL_SCALE_OFFSET),
		MXC_ISI_DEBUG_REG(CHNL_CROP_ULC),
		MXC_ISI_DEBUG_REG(CHNL_CROP_LRC),
		MXC_ISI_DEBUG_REG(CHNL_CSC_COEFF0),
		MXC_ISI_DEBUG_REG(CHNL_CSC_COEFF1),
		MXC_ISI_DEBUG_REG(CHNL_CSC_COEFF2),
		MXC_ISI_DEBUG_REG(CHNL_CSC_COEFF3),
		MXC_ISI_DEBUG_REG(CHNL_CSC_COEFF4),
		MXC_ISI_DEBUG_REG(CHNL_CSC_COEFF5),
		MXC_ISI_DEBUG_REG(CHNL_ROI_0_ALPHA),
		MXC_ISI_DEBUG_REG(CHNL_ROI_0_ULC),
		MXC_ISI_DEBUG_REG(CHNL_ROI_0_LRC),
		MXC_ISI_DEBUG_REG(CHNL_ROI_1_ALPHA),
		MXC_ISI_DEBUG_REG(CHNL_ROI_1_ULC),
		MXC_ISI_DEBUG_REG(CHNL_ROI_1_LRC),
		MXC_ISI_DEBUG_REG(CHNL_ROI_2_ALPHA),
		MXC_ISI_DEBUG_REG(CHNL_ROI_2_ULC),
		MXC_ISI_DEBUG_REG(CHNL_ROI_2_LRC),
		MXC_ISI_DEBUG_REG(CHNL_ROI_3_ALPHA),
		MXC_ISI_DEBUG_REG(CHNL_ROI_3_ULC),
		MXC_ISI_DEBUG_REG(CHNL_ROI_3_LRC),
		MXC_ISI_DEBUG_REG(CHNL_OUT_BUF1_ADDR_Y),
		MXC_ISI_DEBUG_REG(CHNL_OUT_BUF1_ADDR_U),
		MXC_ISI_DEBUG_REG(CHNL_OUT_BUF1_ADDR_V),
		MXC_ISI_DEBUG_REG(CHNL_OUT_BUF_PITCH),
		MXC_ISI_DEBUG_REG(CHNL_IN_BUF_ADDR),
		MXC_ISI_DEBUG_REG(CHNL_IN_BUF_PITCH),
		MXC_ISI_DEBUG_REG(CHNL_MEM_RD_CTRL),
		MXC_ISI_DEBUG_REG(CHNL_OUT_BUF2_ADDR_Y),
		MXC_ISI_DEBUG_REG(CHNL_OUT_BUF2_ADDR_U),
		MXC_ISI_DEBUG_REG(CHNL_OUT_BUF2_ADDR_V),
		MXC_ISI_DEBUG_REG(CHNL_SCL_IMG_CFG),
		MXC_ISI_DEBUG_REG(CHNL_FLOW_CTRL),
	};
	/* These registers contain the upper 4 bits of 36-bit DMA addresses. */
	static const struct debug_regs registers_36bit_dma[] = {
		MXC_ISI_DEBUG_REG(CHNL_Y_BUF1_XTND_ADDR),
		MXC_ISI_DEBUG_REG(CHNL_U_BUF1_XTND_ADDR),
		MXC_ISI_DEBUG_REG(CHNL_V_BUF1_XTND_ADDR),
		MXC_ISI_DEBUG_REG(CHNL_Y_BUF2_XTND_ADDR),
		MXC_ISI_DEBUG_REG(CHNL_U_BUF2_XTND_ADDR),
		MXC_ISI_DEBUG_REG(CHNL_V_BUF2_XTND_ADDR),
		MXC_ISI_DEBUG_REG(CHNL_IN_BUF_XTND_ADDR),
	};

	struct mxc_isi_pipe *pipe = m->private;
	unsigned int i;

	if (!pm_runtime_get_if_in_use(pipe->isi->dev))
		return 0;

	seq_printf(m, "--- ISI pipe %u registers ---\n", pipe->id);

	for (i = 0; i < ARRAY_SIZE(registers); ++i)
		seq_printf(m, "%21s[0x%02x]: 0x%08x\n",
			   registers[i].name, registers[i].offset,
			   mxc_isi_read(pipe, registers[i].offset));

	if (pipe->isi->pdata->has_36bit_dma) {
		for (i = 0; i < ARRAY_SIZE(registers_36bit_dma); ++i) {
			const struct debug_regs *reg = &registers_36bit_dma[i];

			seq_printf(m, "%21s[0x%02x]: 0x%08x\n",
				   reg->name, reg->offset,
				   mxc_isi_read(pipe, reg->offset));
		}
	}

	pm_runtime_put(pipe->isi->dev);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mxc_isi_debug_dump_regs);

static int mxc_isi_debug_vc_ids_show(struct seq_file *m, void *private)
{
	struct mxc_isi_pipe *pipe = m->private;

	for (unsigned int i = 0; i < ARRAY_SIZE(pipe->vc_ids); ++i)
		seq_printf(m, "%d ", pipe->vc_ids[i]);

	seq_printf(m, "\n");
	return 0;
}

static ssize_t mxc_isi_debug_vc_ids_write(struct file *file,
					  const char __user *user_buf,
					  size_t len, loff_t *pos)
{
	struct seq_file *sfile = file->private_data;
	struct mxc_isi_pipe *pipe = sfile->private;
	char *buf __free(kfree) = NULL;
	char *p;
	int ret;

	buf = memdup_user_nul(user_buf, len);
	if (IS_ERR(buf)) {
		ret = PTR_ERR(buf);
		buf = NULL;
		return ret;
	}

	p = buf;

	for (unsigned int i = 0; i < ARRAY_SIZE(pipe->vc_ids); ++i) {
		long vc_id;
		char *end;

		if (p - buf >= len)
			return len;

		p = skip_spaces(p);
		if (*p == '\0')
			return len;

		for (end = p; !isspace(*end); ++end) {
			if (*end == '\0')
				break;
		}

		*end = '\0';

		ret = kstrtol(p, 10, &vc_id);
		if (ret)
			return ret;

		if (vc_id < -1 || vc_id > 3)
			return -EINVAL;

		pipe->vc_ids[i] = vc_id;

		p = end + 1;
	}

	return len;
}
DEFINE_SHOW_STORE_ATTRIBUTE(mxc_isi_debug_vc_ids);

void mxc_isi_debug_init(struct mxc_isi_dev *isi)
{
	unsigned int i;

	isi->debugfs_root = debugfs_create_dir(dev_name(isi->dev), NULL);

	for (i = 0; i < isi->pdata->num_channels; ++i) {
		struct mxc_isi_pipe *pipe = &isi->pipes[i];
		char name[8];

		sprintf(name, "pipe%u", pipe->id);
		debugfs_create_file(name, 0444, isi->debugfs_root, pipe,
				    &mxc_isi_debug_dump_regs_fops);

		sprintf(name, "vc_ids%u", pipe->id);
		debugfs_create_file(name, 0x600, isi->debugfs_root, pipe,
				    &mxc_isi_debug_vc_ids_fops);
	}
}

void mxc_isi_debug_cleanup(struct mxc_isi_dev *isi)
{
	debugfs_remove_recursive(isi->debugfs_root);
}
