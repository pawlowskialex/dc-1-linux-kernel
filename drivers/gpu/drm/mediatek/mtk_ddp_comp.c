// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2015 MediaTek Inc.
 * Authors:
 *	YT Shen <yt.shen@mediatek.com>
 *	CK Hu <ck.hu@mediatek.com>
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/component.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/soc/mediatek/mtk-cmdq.h>
#include <drm/display/drm_dsc.h>
#include <drm/drm_print.h>

#include "mtk_crtc.h"
#include "mtk_ddp_comp.h"
#include "mtk_disp_drv.h"
#include "mtk_drm_drv.h"
#include "mtk_plane.h"


#define DISP_REG_DITHER_EN			0x0000
#define DITHER_EN				BIT(0)
#define DISP_REG_DITHER_CFG			0x0020
#define DITHER_RELAY_MODE			BIT(0)
#define DITHER_ENGINE_EN			BIT(1)
#define DISP_DITHERING				BIT(2)
#define DISP_REG_DITHER_SIZE			0x0030
#define DISP_REG_DITHER_5			0x0114
#define DISP_REG_DITHER_7			0x011c
#define DISP_REG_DITHER_15			0x013c
#define DITHER_LSB_ERR_SHIFT_R(x)		(((x) & 0x7) << 28)
#define DITHER_ADD_LSHIFT_R(x)			(((x) & 0x7) << 20)
#define DITHER_NEW_BIT_MODE			BIT(0)
#define DISP_REG_DITHER_16			0x0140
#define DITHER_LSB_ERR_SHIFT_B(x)		(((x) & 0x7) << 28)
#define DITHER_ADD_LSHIFT_B(x)			(((x) & 0x7) << 20)
#define DITHER_LSB_ERR_SHIFT_G(x)		(((x) & 0x7) << 12)
#define DITHER_ADD_LSHIFT_G(x)			(((x) & 0x7) << 4)

#define DISP_REG_DSC_CON			0x0000
#define DSC_EN					BIT(0)
#define DSC_DUAL_INOUT				BIT(2)
#define DSC_BYPASS				BIT(4)
#define DSC_EMPTY_FLAG_SEL			GENMASK(15, 14)
#define DSC_UFOE_SEL				BIT(16)
#define DISP_REG_DSC_SPR			0x0014
#define DISP_REG_DSC_PIC_W			0x0018
#define DSC_PIC_GROUP_WIDTH_M1				GENMASK(31, 16)
#define DSC_PIC_WIDTH					GENMASK(15, 0)
#define DISP_REG_DSC_PIC_H			0x001c
#define DSC_PIC_HEIGHT_M1				GENMASK(31, 16)
#define DSC_PIC_HEIGHT_EXT_M1				GENMASK(15, 0)
#define DISP_REG_DSC_SLICE_W			0x0020
#define DSC_SLICE_GROUP_WIDTH_M1			GENMASK(31, 16)
#define DSC_SLICE_WIDTH					GENMASK(15, 0)
#define DISP_REG_DSC_SLICE_H			0x0024
#define DSC_SLICE_ROWS_M1				GENMASK(31, 16)
#define DSC_SLICE_HEIGHT_M1				GENMASK(15, 0)
#define DISP_REG_DSC_CHUNK_SIZE			0x0028
#define DISP_REG_DSC_BUF_SIZE			0x002c
#define DISP_REG_DSC_MODE			0x0030
#define DSC_MODE_CFG					GENMASK(15, 0)
#define DISP_REG_DSC_CFG			0x0034
#define DISP_REG_DSC_PAD			0x0038
#define DISP_REG_DSC_ENC_WIDTH			0x003c
#define DSC_ENC_PIC_WIDTH				GENMASK(31, 16)
#define DSC_ENC_SLICE_WIDTH				GENMASK(15, 0)
#define DISP_REG_DSC_OBUF			0x0070
#define DISP_REG_DSC_PPS(n)			(0x0080 + 4 * (n))
#define DSC_PPS_NUM				20
#define DSC_PPS0_LINE_BUF_DEPTH				GENMASK(3, 0)
#define DSC_PPS0_BPC					GENMASK(7, 4)
#define DSC_PPS0_BPP					GENMASK(17, 8)
#define DSC_PPS0_RGB_BLOCK_PRED				GENMASK(19, 18)
#define DSC_RANGE_MIN_QP				GENMASK(4, 0)
#define DSC_RANGE_MAX_QP				GENMASK(9, 5)
#define DSC_RANGE_BPG_OFFSET				GENMASK(15, 10)
#define DISP_REG_DSC_SHADOW			0x0200
#define DSC_FORCE_COMMIT				BIT(0)

#define DISP_REG_OD_EN				0x0000
#define DISP_REG_OD_CFG				0x0020
#define OD_RELAYMODE				BIT(0)
#define DISP_REG_OD_SIZE			0x0030

#define DISP_REG_POSTMASK_EN			0x0000
#define POSTMASK_EN					BIT(0)
#define DISP_REG_POSTMASK_CFG			0x0020
#define POSTMASK_RELAY_MODE				BIT(0)
#define DISP_REG_POSTMASK_SIZE			0x0030

#define DISP_REG_UFO_START			0x0000
#define UFO_BYPASS				BIT(2)

/**
 * struct mtk_dsc_data - DSC encoder configuration
 * @con: DSC_CON value when encoding, without DSC_EN and the DSC 1.2 select
 * @mode: DSC_MODE bits 15:0 for two slices per line in video mode
 * @cfg: DSC_CFG value
 * @obuf: DSC_OBUF value
 * @shadow_mask: DSC_SHADOW bits to set up
 * @shadow: DSC_SHADOW value for @shadow_mask
 *
 * The fields of these registers are not documented; the values are those of
 * the vendor configuration.
 */
struct mtk_dsc_data {
	u32 con;
	u32 mode;
	u32 cfg;
	u32 obuf;
	u32 shadow_mask;
	u32 shadow;
};

struct mtk_ddp_comp_dev {
	struct clk *clk;
	void __iomem *regs;
	struct cmdq_client_reg cmdq_reg;
	const struct mtk_dsc_data *dsc;
	const struct drm_dsc_config *dsc_cfg;
};

void mtk_ddp_write(struct cmdq_pkt *cmdq_pkt, unsigned int value,
		   struct cmdq_client_reg *cmdq_reg, void __iomem *regs,
		   unsigned int offset)
{
#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	if (cmdq_pkt)
		cmdq_pkt_write(cmdq_pkt, cmdq_reg->subsys,
			       cmdq_reg->offset + offset, value);
	else
#endif
		writel(value, regs + offset);
}

void mtk_ddp_write_relaxed(struct cmdq_pkt *cmdq_pkt, unsigned int value,
			   struct cmdq_client_reg *cmdq_reg, void __iomem *regs,
			   unsigned int offset)
{
#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	if (cmdq_pkt)
		cmdq_pkt_write(cmdq_pkt, cmdq_reg->subsys,
			       cmdq_reg->offset + offset, value);
	else
#endif
		writel_relaxed(value, regs + offset);
}

void mtk_ddp_write_mask(struct cmdq_pkt *cmdq_pkt, unsigned int value,
			struct cmdq_client_reg *cmdq_reg, void __iomem *regs,
			unsigned int offset, unsigned int mask)
{
#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	if (cmdq_pkt) {
		cmdq_pkt_write_mask(cmdq_pkt, cmdq_reg->subsys,
				    cmdq_reg->offset + offset, value, mask);
	} else {
#endif
		u32 tmp = readl(regs + offset);

		tmp = (tmp & ~mask) | (value & mask);
		writel(tmp, regs + offset);
#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	}
#endif
}

static int mtk_ddp_clk_enable(struct device *dev)
{
	struct mtk_ddp_comp_dev *priv = dev_get_drvdata(dev);

	return clk_prepare_enable(priv->clk);
}

static void mtk_ddp_clk_disable(struct device *dev)
{
	struct mtk_ddp_comp_dev *priv = dev_get_drvdata(dev);

	clk_disable_unprepare(priv->clk);
}

void mtk_dither_set_common(void __iomem *regs, struct cmdq_client_reg *cmdq_reg,
			   unsigned int bpc, unsigned int cfg,
			   unsigned int dither_en, struct cmdq_pkt *cmdq_pkt)
{
	/* If bpc equal to 0, the dithering function didn't be enabled */
	if (bpc == 0)
		return;

	if (bpc >= MTK_MIN_BPC) {
		mtk_ddp_write(cmdq_pkt, 0, cmdq_reg, regs, DISP_REG_DITHER_5);
		mtk_ddp_write(cmdq_pkt, 0, cmdq_reg, regs, DISP_REG_DITHER_7);
		mtk_ddp_write(cmdq_pkt,
			      DITHER_LSB_ERR_SHIFT_R(MTK_MAX_BPC - bpc) |
			      DITHER_ADD_LSHIFT_R(MTK_MAX_BPC - bpc) |
			      DITHER_NEW_BIT_MODE,
			      cmdq_reg, regs, DISP_REG_DITHER_15);
		mtk_ddp_write(cmdq_pkt,
			      DITHER_LSB_ERR_SHIFT_B(MTK_MAX_BPC - bpc) |
			      DITHER_ADD_LSHIFT_B(MTK_MAX_BPC - bpc) |
			      DITHER_LSB_ERR_SHIFT_G(MTK_MAX_BPC - bpc) |
			      DITHER_ADD_LSHIFT_G(MTK_MAX_BPC - bpc),
			      cmdq_reg, regs, DISP_REG_DITHER_16);
		mtk_ddp_write(cmdq_pkt, dither_en, cmdq_reg, regs, cfg);
	}
}

static void mtk_dither_config(struct device *dev, unsigned int w,
			      unsigned int h, unsigned int vrefresh,
			      unsigned int bpc, struct cmdq_pkt *cmdq_pkt)
{
	struct mtk_ddp_comp_dev *priv = dev_get_drvdata(dev);

	mtk_ddp_write(cmdq_pkt, w << 16 | h, &priv->cmdq_reg, priv->regs, DISP_REG_DITHER_SIZE);
	mtk_ddp_write(cmdq_pkt, DITHER_RELAY_MODE, &priv->cmdq_reg, priv->regs,
		      DISP_REG_DITHER_CFG);
	mtk_dither_set_common(priv->regs, &priv->cmdq_reg, bpc, DISP_REG_DITHER_CFG,
			      DITHER_ENGINE_EN, cmdq_pkt);
}

static void mtk_dither_start(struct device *dev)
{
	struct mtk_ddp_comp_dev *priv = dev_get_drvdata(dev);

	writel(DITHER_EN, priv->regs + DISP_REG_DITHER_EN);
}

static void mtk_dither_stop(struct device *dev)
{
	struct mtk_ddp_comp_dev *priv = dev_get_drvdata(dev);

	writel_relaxed(0x0, priv->regs + DISP_REG_DITHER_EN);
}

static void mtk_dither_set(struct device *dev, unsigned int bpc,
			   unsigned int cfg, struct cmdq_pkt *cmdq_pkt)
{
	struct mtk_ddp_comp_dev *priv = dev_get_drvdata(dev);

	mtk_dither_set_common(priv->regs, &priv->cmdq_reg, bpc, cfg,
			      DISP_DITHERING, cmdq_pkt);
}

static bool mtk_dsc_config_supported(struct device *dev,
				     const struct drm_dsc_config *dsc,
				     unsigned int w, unsigned int h)
{
	if (dsc->pic_width != w || dsc->pic_height != h ||
	    dsc->slice_count != 2 ||
	    dsc->slice_width * dsc->slice_count != dsc->pic_width ||
	    !dsc->slice_height || !dsc->slice_chunk_size ||
	    !dsc->rc_model_size) {
		dev_dbg(dev, "unsupported DSC geometry %ux%u, %u slices of %ux%u\n",
			dsc->pic_width, dsc->pic_height, dsc->slice_count,
			dsc->slice_width, dsc->slice_height);
		return false;
	}

	/* Only RGB input with block prediction has a known PPS encoding. */
	if (!dsc->convert_rgb || !dsc->block_pred_enable || dsc->simple_422 ||
	    dsc->native_422 || dsc->native_420 || dsc->vbr_enable) {
		dev_dbg(dev, "unsupported DSC coding mode\n");
		return false;
	}

	return true;
}

static void mtk_dsc_write_pps(struct mtk_ddp_comp_dev *priv,
			      const struct drm_dsc_config *dsc,
			      struct cmdq_pkt *cmdq_pkt)
{
	u32 pps[DSC_PPS_NUM] = {};
	unsigned int i;

	pps[0] = FIELD_PREP(DSC_PPS0_LINE_BUF_DEPTH, dsc->line_buf_depth) |
		 FIELD_PREP(DSC_PPS0_BPC, dsc->bits_per_component) |
		 FIELD_PREP(DSC_PPS0_BPP, dsc->bits_per_pixel) |
		 DSC_PPS0_RGB_BLOCK_PRED;
	pps[1] = dsc->initial_xmit_delay | dsc->initial_dec_delay << 16;
	pps[2] = dsc->initial_scale_value | dsc->scale_increment_interval << 16;
	pps[3] = dsc->scale_decrement_interval |
		 dsc->first_line_bpg_offset << 16;
	pps[4] = dsc->nfl_bpg_offset | dsc->slice_bpg_offset << 16;
	pps[5] = dsc->initial_offset | dsc->final_offset << 16;
	pps[6] = dsc->flatness_min_qp | dsc->flatness_max_qp << 8 |
		 dsc->rc_model_size << 16;
	pps[7] = dsc->rc_edge_factor | dsc->rc_quant_incr_limit0 << 8 |
		 dsc->rc_quant_incr_limit1 << 16 |
		 dsc->rc_tgt_offset_low << 24 | dsc->rc_tgt_offset_high << 28;

	for (i = 0; i < ARRAY_SIZE(dsc->rc_buf_thresh); i++)
		pps[8 + i / 4] |= dsc->rc_buf_thresh[i] << (8 * (i % 4));

	for (i = 0; i < DSC_NUM_BUF_RANGES; i++) {
		const struct drm_dsc_rc_range_parameters *range =
			&dsc->rc_range_params[i];
		u32 val = FIELD_PREP(DSC_RANGE_MIN_QP, range->range_min_qp) |
			  FIELD_PREP(DSC_RANGE_MAX_QP, range->range_max_qp) |
			  FIELD_PREP(DSC_RANGE_BPG_OFFSET,
				     range->range_bpg_offset);

		pps[12 + i / 2] |= val << (16 * (i % 2));
	}

	for (i = 0; i < DSC_PPS_NUM; i++)
		mtk_ddp_write(cmdq_pkt, pps[i], &priv->cmdq_reg, priv->regs,
			      DISP_REG_DSC_PPS(i));
}

static void mtk_dsc_config_encoder(struct mtk_ddp_comp_dev *priv,
				   const struct drm_dsc_config *dsc,
				   struct cmdq_pkt *cmdq_pkt)
{
	const struct mtk_dsc_data *data = priv->dsc;
	unsigned int height_ext = roundup(dsc->pic_height, dsc->slice_height);
	u32 val;

	mtk_ddp_write(cmdq_pkt, 0, &priv->cmdq_reg, priv->regs,
		      DISP_REG_DSC_SPR);
	mtk_ddp_write(cmdq_pkt, data->obuf, &priv->cmdq_reg, priv->regs,
		      DISP_REG_DSC_OBUF);
	val = FIELD_PREP(DSC_ENC_PIC_WIDTH, dsc->pic_width) |
	      FIELD_PREP(DSC_ENC_SLICE_WIDTH, dsc->slice_width);
	mtk_ddp_write(cmdq_pkt, val, &priv->cmdq_reg, priv->regs,
		      DISP_REG_DSC_ENC_WIDTH);
	val = data->con;
	if (dsc->dsc_version_minor == 2)
		val |= FIELD_PREP(DSC_EMPTY_FLAG_SEL, 1);
	mtk_ddp_write(cmdq_pkt, val, &priv->cmdq_reg, priv->regs,
		      DISP_REG_DSC_CON);

	val = FIELD_PREP(DSC_PIC_GROUP_WIDTH_M1,
			 DIV_ROUND_UP(dsc->pic_width, 3) - 1) |
	      FIELD_PREP(DSC_PIC_WIDTH, dsc->pic_width);
	mtk_ddp_write(cmdq_pkt, val, &priv->cmdq_reg, priv->regs,
		      DISP_REG_DSC_PIC_W);
	val = FIELD_PREP(DSC_PIC_HEIGHT_M1, dsc->pic_height - 1) |
	      FIELD_PREP(DSC_PIC_HEIGHT_EXT_M1, height_ext - 1);
	mtk_ddp_write(cmdq_pkt, val, &priv->cmdq_reg, priv->regs,
		      DISP_REG_DSC_PIC_H);
	val = FIELD_PREP(DSC_SLICE_GROUP_WIDTH_M1,
			 DIV_ROUND_UP(dsc->slice_width, 3) - 1) |
	      FIELD_PREP(DSC_SLICE_WIDTH, dsc->slice_width);
	mtk_ddp_write(cmdq_pkt, val, &priv->cmdq_reg, priv->regs,
		      DISP_REG_DSC_SLICE_W);
	val = FIELD_PREP(DSC_SLICE_ROWS_M1,
			 height_ext / dsc->slice_height - 1) |
	      FIELD_PREP(DSC_SLICE_HEIGHT_M1, dsc->slice_height - 1);
	mtk_ddp_write(cmdq_pkt, val, &priv->cmdq_reg, priv->regs,
		      DISP_REG_DSC_SLICE_H);
	mtk_ddp_write(cmdq_pkt, dsc->slice_chunk_size, &priv->cmdq_reg,
		      priv->regs, DISP_REG_DSC_CHUNK_SIZE);
	mtk_ddp_write(cmdq_pkt, dsc->slice_chunk_size * dsc->slice_height,
		      &priv->cmdq_reg, priv->regs, DISP_REG_DSC_BUF_SIZE);
	mtk_ddp_write(cmdq_pkt, 0, &priv->cmdq_reg, priv->regs,
		      DISP_REG_DSC_PAD);
	mtk_ddp_write_mask(cmdq_pkt, data->mode, &priv->cmdq_reg, priv->regs,
			   DISP_REG_DSC_MODE, DSC_MODE_CFG);
	mtk_ddp_write(cmdq_pkt, data->cfg, &priv->cmdq_reg, priv->regs,
		      DISP_REG_DSC_CFG);
	mtk_ddp_write_mask(cmdq_pkt, data->shadow, &priv->cmdq_reg, priv->regs,
			   DISP_REG_DSC_SHADOW, data->shadow_mask);

	mtk_dsc_write_pps(priv, dsc, cmdq_pkt);
}

static void mtk_dsc_config(struct device *dev, unsigned int w,
			   unsigned int h, unsigned int vrefresh,
			   unsigned int bpc, struct cmdq_pkt *cmdq_pkt)
{
	struct mtk_ddp_comp_dev *priv = dev_get_drvdata(dev);

	/* mtk_dsc_mode_valid() has accepted the configuration for this mode */
	if (priv->dsc_cfg) {
		mtk_dsc_config_encoder(priv, priv->dsc_cfg, cmdq_pkt);
		return;
	}

	/* dsc bypass mode */
	mtk_ddp_write_mask(cmdq_pkt, DSC_BYPASS, &priv->cmdq_reg, priv->regs,
			   DISP_REG_DSC_CON, DSC_BYPASS);
	mtk_ddp_write_mask(cmdq_pkt, DSC_UFOE_SEL, &priv->cmdq_reg, priv->regs,
			   DISP_REG_DSC_CON, DSC_UFOE_SEL);
	mtk_ddp_write_mask(cmdq_pkt, DSC_DUAL_INOUT, &priv->cmdq_reg, priv->regs,
			   DISP_REG_DSC_CON, DSC_DUAL_INOUT);
}

static void mtk_dsc_start(struct device *dev)
{
	struct mtk_ddp_comp_dev *priv = dev_get_drvdata(dev);

	if (priv->dsc)
		mtk_ddp_write_mask(NULL, DSC_FORCE_COMMIT, &priv->cmdq_reg,
				   priv->regs, DISP_REG_DSC_SHADOW,
				   DSC_FORCE_COMMIT);

	/* write with mask to reserve the value set in mtk_dsc_config */
	mtk_ddp_write_mask(NULL, DSC_EN, &priv->cmdq_reg, priv->regs, DISP_REG_DSC_CON, DSC_EN);
}

static void mtk_dsc_stop(struct device *dev)
{
	struct mtk_ddp_comp_dev *priv = dev_get_drvdata(dev);

	writel_relaxed(0x0, priv->regs + DISP_REG_DSC_CON);
}

static enum drm_mode_status mtk_dsc_mode_valid(struct device *dev,
					       const struct drm_display_mode *mode)
{
	struct mtk_ddp_comp_dev *priv = dev_get_drvdata(dev);

	/* Without a configuration the stream passes through uncompressed */
	if (!priv->dsc_cfg)
		return MODE_OK;

	if (!priv->dsc || !mtk_dsc_config_supported(dev, priv->dsc_cfg,
						    mode->hdisplay,
						    mode->vdisplay))
		return MODE_BAD;

	return MODE_OK;
}

static void mtk_dsc_set_dsc_config(struct device *dev,
				   const struct drm_dsc_config *dsc)
{
	struct mtk_ddp_comp_dev *priv = dev_get_drvdata(dev);

	priv->dsc_cfg = dsc;
}

static void mtk_od_config(struct device *dev, unsigned int w,
			  unsigned int h, unsigned int vrefresh,
			  unsigned int bpc, struct cmdq_pkt *cmdq_pkt)
{
	struct mtk_ddp_comp_dev *priv = dev_get_drvdata(dev);

	mtk_ddp_write(cmdq_pkt, w << 16 | h, &priv->cmdq_reg, priv->regs, DISP_REG_OD_SIZE);
	mtk_ddp_write(cmdq_pkt, OD_RELAYMODE, &priv->cmdq_reg, priv->regs, DISP_REG_OD_CFG);
	mtk_dither_set(dev, bpc, DISP_REG_OD_CFG, cmdq_pkt);
}

static void mtk_od_start(struct device *dev)
{
	struct mtk_ddp_comp_dev *priv = dev_get_drvdata(dev);

	writel(1, priv->regs + DISP_REG_OD_EN);
}

static void mtk_postmask_config(struct device *dev, unsigned int w,
				unsigned int h, unsigned int vrefresh,
				unsigned int bpc, struct cmdq_pkt *cmdq_pkt)
{
	struct mtk_ddp_comp_dev *priv = dev_get_drvdata(dev);

	mtk_ddp_write(cmdq_pkt, w << 16 | h, &priv->cmdq_reg, priv->regs,
		      DISP_REG_POSTMASK_SIZE);
	mtk_ddp_write(cmdq_pkt, POSTMASK_RELAY_MODE, &priv->cmdq_reg,
		      priv->regs, DISP_REG_POSTMASK_CFG);
}

static void mtk_postmask_start(struct device *dev)
{
	struct mtk_ddp_comp_dev *priv = dev_get_drvdata(dev);

	writel(POSTMASK_EN, priv->regs + DISP_REG_POSTMASK_EN);
}

static void mtk_postmask_stop(struct device *dev)
{
	struct mtk_ddp_comp_dev *priv = dev_get_drvdata(dev);

	writel_relaxed(0x0, priv->regs + DISP_REG_POSTMASK_EN);
}

static void mtk_ufoe_start(struct device *dev)
{
	struct mtk_ddp_comp_dev *priv = dev_get_drvdata(dev);

	writel(UFO_BYPASS, priv->regs + DISP_REG_UFO_START);
}

static const struct mtk_ddp_comp_funcs ddp_aal = {
	.clk_enable = mtk_aal_clk_enable,
	.clk_disable = mtk_aal_clk_disable,
	.gamma_get_lut_size = mtk_aal_gamma_get_lut_size,
	.gamma_set = mtk_aal_gamma_set,
	.config = mtk_aal_config,
	.start = mtk_aal_start,
	.stop = mtk_aal_stop,
};

static const struct mtk_ddp_comp_funcs ddp_ccorr = {
	.clk_enable = mtk_ccorr_clk_enable,
	.clk_disable = mtk_ccorr_clk_disable,
	.config = mtk_ccorr_config,
	.start = mtk_ccorr_start,
	.stop = mtk_ccorr_stop,
	.ctm_set = mtk_ccorr_ctm_set,
};

static const struct mtk_ddp_comp_funcs ddp_color = {
	.clk_enable = mtk_color_clk_enable,
	.clk_disable = mtk_color_clk_disable,
	.config = mtk_color_config,
	.start = mtk_color_start,
};

static const struct mtk_ddp_comp_funcs ddp_dither = {
	.clk_enable = mtk_ddp_clk_enable,
	.clk_disable = mtk_ddp_clk_disable,
	.config = mtk_dither_config,
	.start = mtk_dither_start,
	.stop = mtk_dither_stop,
};

static const struct mtk_ddp_comp_funcs ddp_dpi = {
	.start = mtk_dpi_start,
	.stop = mtk_dpi_stop,
	.encoder_index = mtk_dpi_encoder_index,
};

static const struct mtk_ddp_comp_funcs ddp_dsc = {
	.clk_enable = mtk_ddp_clk_enable,
	.clk_disable = mtk_ddp_clk_disable,
	.config = mtk_dsc_config,
	.start = mtk_dsc_start,
	.stop = mtk_dsc_stop,
	.mode_valid = mtk_dsc_mode_valid,
	.set_dsc_config = mtk_dsc_set_dsc_config,
};

static const struct mtk_ddp_comp_funcs ddp_dsi = {
	.start = mtk_dsi_ddp_start,
	.stop = mtk_dsi_ddp_stop,
	.encoder_index = mtk_dsi_encoder_index,
	.vrr_enable = mtk_dsi_vrr_enable,
	.vrr_disable = mtk_dsi_vrr_disable,
	.vrr_state = mtk_dsi_vrr_state,
	.vrr_start_frame = mtk_dsi_vrr_start_frame,
	.get_dsc_config = mtk_dsi_get_dsc_config,
};

static const struct mtk_ddp_comp_funcs ddp_gamma = {
	.clk_enable = mtk_gamma_clk_enable,
	.clk_disable = mtk_gamma_clk_disable,
	.gamma_get_lut_size = mtk_gamma_get_lut_size,
	.gamma_set = mtk_gamma_set,
	.config = mtk_gamma_config,
	.start = mtk_gamma_start,
	.stop = mtk_gamma_stop,
};

static const struct mtk_ddp_comp_funcs ddp_merge = {
	.clk_enable = mtk_merge_clk_enable,
	.clk_disable = mtk_merge_clk_disable,
	.start = mtk_merge_start,
	.stop = mtk_merge_stop,
	.config = mtk_merge_config,
};

static const struct mtk_ddp_comp_funcs ddp_od = {
	.clk_enable = mtk_ddp_clk_enable,
	.clk_disable = mtk_ddp_clk_disable,
	.config = mtk_od_config,
	.start = mtk_od_start,
};

static const struct mtk_ddp_comp_funcs ddp_ovl = {
	.clk_enable = mtk_ovl_clk_enable,
	.clk_disable = mtk_ovl_clk_disable,
	.config = mtk_ovl_config,
	.start = mtk_ovl_start,
	.stop = mtk_ovl_stop,
	.register_vblank_cb = mtk_ovl_register_vblank_cb,
	.unregister_vblank_cb = mtk_ovl_unregister_vblank_cb,
	.enable_vblank = mtk_ovl_enable_vblank,
	.disable_vblank = mtk_ovl_disable_vblank,
	.frame_idle = mtk_ovl_frame_idle,
	.supported_rotations = mtk_ovl_supported_rotations,
	.layer_nr = mtk_ovl_layer_nr,
	.layer_check = mtk_ovl_layer_check,
	.layer_config = mtk_ovl_layer_config,
	.bgclr_in_on = mtk_ovl_bgclr_in_on,
	.bgclr_in_off = mtk_ovl_bgclr_in_off,
	.get_blend_modes = mtk_ovl_get_blend_modes,
	.get_formats = mtk_ovl_get_formats,
	.get_num_formats = mtk_ovl_get_num_formats,
	.is_afbc_supported = mtk_ovl_is_afbc_supported,
};

static const struct mtk_ddp_comp_funcs ddp_postmask = {
	.clk_enable = mtk_ddp_clk_enable,
	.clk_disable = mtk_ddp_clk_disable,
	.config = mtk_postmask_config,
	.start = mtk_postmask_start,
	.stop = mtk_postmask_stop,
};

static const struct mtk_ddp_comp_funcs ddp_rdma = {
	.clk_enable = mtk_rdma_clk_enable,
	.clk_disable = mtk_rdma_clk_disable,
	.config = mtk_rdma_config,
	.start = mtk_rdma_start,
	.stop = mtk_rdma_stop,
	.register_vblank_cb = mtk_rdma_register_vblank_cb,
	.unregister_vblank_cb = mtk_rdma_unregister_vblank_cb,
	.enable_vblank = mtk_rdma_enable_vblank,
	.disable_vblank = mtk_rdma_disable_vblank,
	.layer_nr = mtk_rdma_layer_nr,
	.layer_config = mtk_rdma_layer_config,
	.get_formats = mtk_rdma_get_formats,
	.get_num_formats = mtk_rdma_get_num_formats,
};

static const struct mtk_ddp_comp_funcs ddp_ufoe = {
	.clk_enable = mtk_ddp_clk_enable,
	.clk_disable = mtk_ddp_clk_disable,
	.start = mtk_ufoe_start,
};

static const struct mtk_ddp_comp_funcs ddp_ovl_adaptor = {
	.power_on = mtk_ovl_adaptor_power_on,
	.power_off = mtk_ovl_adaptor_power_off,
	.clk_enable = mtk_ovl_adaptor_clk_enable,
	.clk_disable = mtk_ovl_adaptor_clk_disable,
	.config = mtk_ovl_adaptor_config,
	.start = mtk_ovl_adaptor_start,
	.stop = mtk_ovl_adaptor_stop,
	.layer_nr = mtk_ovl_adaptor_layer_nr,
	.layer_config = mtk_ovl_adaptor_layer_config,
	.register_vblank_cb = mtk_ovl_adaptor_register_vblank_cb,
	.unregister_vblank_cb = mtk_ovl_adaptor_unregister_vblank_cb,
	.enable_vblank = mtk_ovl_adaptor_enable_vblank,
	.disable_vblank = mtk_ovl_adaptor_disable_vblank,
	.dma_dev_get = mtk_ovl_adaptor_dma_dev_get,
	.connect = mtk_ovl_adaptor_connect,
	.disconnect = mtk_ovl_adaptor_disconnect,
	.add = mtk_ovl_adaptor_add_comp,
	.remove = mtk_ovl_adaptor_remove_comp,
	.get_blend_modes = mtk_ovl_adaptor_get_blend_modes,
	.get_formats = mtk_ovl_adaptor_get_formats,
	.get_num_formats = mtk_ovl_adaptor_get_num_formats,
	.mode_valid = mtk_ovl_adaptor_mode_valid,
};

static const char * const mtk_ddp_comp_stem[MTK_DDP_COMP_TYPE_MAX] = {
	[MTK_DISP_AAL] = "aal",
	[MTK_DISP_BLS] = "bls",
	[MTK_DISP_CCORR] = "ccorr",
	[MTK_DISP_COLOR] = "color",
	[MTK_DISP_DITHER] = "dither",
	[MTK_DISP_DSC] = "dsc",
	[MTK_DISP_GAMMA] = "gamma",
	[MTK_DISP_MERGE] = "merge",
	[MTK_DISP_MUTEX] = "mutex",
	[MTK_DISP_OD] = "od",
	[MTK_DISP_OVL] = "ovl",
	[MTK_DISP_OVL_2L] = "ovl-2l",
	[MTK_DISP_OVL_ADAPTOR] = "ovl_adaptor",
	[MTK_DISP_POSTMASK] = "postmask",
	[MTK_DISP_PWM] = "pwm",
	[MTK_DISP_RDMA] = "rdma",
	[MTK_DISP_UFOE] = "ufoe",
	[MTK_DISP_WDMA] = "wdma",
	[MTK_DP_INTF] = "dp-intf",
	[MTK_DPI] = "dpi",
	[MTK_DSI] = "dsi",
};

struct mtk_ddp_comp_match {
	enum mtk_ddp_comp_type type;
	int alias_id;
	const struct mtk_ddp_comp_funcs *funcs;
};

static const struct mtk_ddp_comp_match mtk_ddp_matches[DDP_COMPONENT_DRM_ID_MAX] = {
	[DDP_COMPONENT_AAL0]		= { MTK_DISP_AAL,		0, &ddp_aal },
	[DDP_COMPONENT_AAL1]		= { MTK_DISP_AAL,		1, &ddp_aal },
	[DDP_COMPONENT_BLS]		= { MTK_DISP_BLS,		0, NULL },
	[DDP_COMPONENT_CCORR]		= { MTK_DISP_CCORR,		0, &ddp_ccorr },
	[DDP_COMPONENT_COLOR0]		= { MTK_DISP_COLOR,		0, &ddp_color },
	[DDP_COMPONENT_COLOR1]		= { MTK_DISP_COLOR,		1, &ddp_color },
	[DDP_COMPONENT_DITHER0]		= { MTK_DISP_DITHER,		0, &ddp_dither },
	[DDP_COMPONENT_DP_INTF0]	= { MTK_DP_INTF,		0, &ddp_dpi },
	[DDP_COMPONENT_DP_INTF1]	= { MTK_DP_INTF,		1, &ddp_dpi },
	[DDP_COMPONENT_DPI0]		= { MTK_DPI,			0, &ddp_dpi },
	[DDP_COMPONENT_DPI1]		= { MTK_DPI,			1, &ddp_dpi },
	[DDP_COMPONENT_DRM_OVL_ADAPTOR]	= { MTK_DISP_OVL_ADAPTOR,	0, &ddp_ovl_adaptor },
	[DDP_COMPONENT_DSC0]		= { MTK_DISP_DSC,		0, &ddp_dsc },
	[DDP_COMPONENT_DSC1]		= { MTK_DISP_DSC,		1, &ddp_dsc },
	[DDP_COMPONENT_DSI0]		= { MTK_DSI,			0, &ddp_dsi },
	[DDP_COMPONENT_DSI1]		= { MTK_DSI,			1, &ddp_dsi },
	[DDP_COMPONENT_DSI2]		= { MTK_DSI,			2, &ddp_dsi },
	[DDP_COMPONENT_DSI3]		= { MTK_DSI,			3, &ddp_dsi },
	[DDP_COMPONENT_GAMMA]		= { MTK_DISP_GAMMA,		0, &ddp_gamma },
	[DDP_COMPONENT_MERGE0]		= { MTK_DISP_MERGE,		0, &ddp_merge },
	[DDP_COMPONENT_MERGE1]		= { MTK_DISP_MERGE,		1, &ddp_merge },
	[DDP_COMPONENT_MERGE2]		= { MTK_DISP_MERGE,		2, &ddp_merge },
	[DDP_COMPONENT_MERGE3]		= { MTK_DISP_MERGE,		3, &ddp_merge },
	[DDP_COMPONENT_MERGE4]		= { MTK_DISP_MERGE,		4, &ddp_merge },
	[DDP_COMPONENT_MERGE5]		= { MTK_DISP_MERGE,		5, &ddp_merge },
	[DDP_COMPONENT_OD0]		= { MTK_DISP_OD,		0, &ddp_od },
	[DDP_COMPONENT_OD1]		= { MTK_DISP_OD,		1, &ddp_od },
	[DDP_COMPONENT_OVL0]		= { MTK_DISP_OVL,		0, &ddp_ovl },
	[DDP_COMPONENT_OVL1]		= { MTK_DISP_OVL,		1, &ddp_ovl },
	[DDP_COMPONENT_OVL_2L0]		= { MTK_DISP_OVL_2L,		0, &ddp_ovl },
	[DDP_COMPONENT_OVL_2L1]		= { MTK_DISP_OVL_2L,		1, &ddp_ovl },
	[DDP_COMPONENT_OVL_2L2]		= { MTK_DISP_OVL_2L,		2, &ddp_ovl },
	[DDP_COMPONENT_POSTMASK0]	= { MTK_DISP_POSTMASK,		0, &ddp_postmask },
	[DDP_COMPONENT_PWM0]		= { MTK_DISP_PWM,		0, NULL },
	[DDP_COMPONENT_PWM1]		= { MTK_DISP_PWM,		1, NULL },
	[DDP_COMPONENT_PWM2]		= { MTK_DISP_PWM,		2, NULL },
	[DDP_COMPONENT_RDMA0]		= { MTK_DISP_RDMA,		0, &ddp_rdma },
	[DDP_COMPONENT_RDMA1]		= { MTK_DISP_RDMA,		1, &ddp_rdma },
	[DDP_COMPONENT_RDMA2]		= { MTK_DISP_RDMA,		2, &ddp_rdma },
	[DDP_COMPONENT_RDMA4]		= { MTK_DISP_RDMA,		4, &ddp_rdma },
	[DDP_COMPONENT_UFOE]		= { MTK_DISP_UFOE,		0, &ddp_ufoe },
	[DDP_COMPONENT_WDMA0]		= { MTK_DISP_WDMA,		0, NULL },
	[DDP_COMPONENT_WDMA1]		= { MTK_DISP_WDMA,		1, NULL },
};

static bool mtk_ddp_comp_find(struct device *dev,
			      const unsigned int *path,
			      unsigned int path_len,
			      struct mtk_ddp_comp *ddp_comp)
{
	unsigned int i;

	if (path == NULL)
		return false;

	for (i = 0U; i < path_len; i++)
		if (dev == ddp_comp[path[i]].dev)
			return true;

	return false;
}

static int mtk_ddp_comp_find_in_route(struct device *dev,
				      const struct mtk_drm_route *routes,
				      unsigned int num_routes,
				      struct mtk_ddp_comp *ddp_comp)
{
	unsigned int i;

	if (!routes)
		return -EINVAL;

	for (i = 0; i < num_routes; i++)
		if (dev == ddp_comp[routes[i].route_ddp].dev)
			return BIT(routes[i].crtc_id);

	return -ENODEV;
}

static bool mtk_ddp_path_available(const unsigned int *path,
				   unsigned int path_len,
				   struct device_node **comp_node)
{
	unsigned int i;

	if (!path || !path_len)
		return false;

	for (i = 0U; i < path_len; i++) {
		/* OVL_ADAPTOR doesn't have a device node */
		if (path[i] == DDP_COMPONENT_DRM_OVL_ADAPTOR)
			continue;

		if (!comp_node[path[i]])
			return false;
	}

	return true;
}

int mtk_ddp_comp_get_id(struct device_node *node,
			enum mtk_ddp_comp_type comp_type)
{
	int id = of_alias_get_id(node, mtk_ddp_comp_stem[comp_type]);
	int i;

	for (i = 0; i < ARRAY_SIZE(mtk_ddp_matches); i++) {
		if (comp_type == mtk_ddp_matches[i].type &&
		    (id < 0 || id == mtk_ddp_matches[i].alias_id))
			return i;
	}

	return -EINVAL;
}

int mtk_find_possible_crtcs(struct drm_device *drm, struct device *dev)
{
	struct mtk_drm_private *private = drm->dev_private;
	const struct mtk_mmsys_driver_data *data;
	struct mtk_drm_private *priv_n;
	int i = 0, j;
	int ret;

	for (j = 0; j < private->data->mmsys_dev_num; j++) {
		priv_n = private->all_drm_private[j];
		data = priv_n->data;

		if (mtk_ddp_path_available(data->main_path, data->main_len,
					   priv_n->comp_node)) {
			if (mtk_ddp_comp_find(dev, data->main_path,
					      data->main_len,
					      priv_n->ddp_comp))
				return BIT(i);
			i++;
		}

		if (mtk_ddp_path_available(data->ext_path, data->ext_len,
					   priv_n->comp_node)) {
			if (mtk_ddp_comp_find(dev, data->ext_path,
					      data->ext_len,
					      priv_n->ddp_comp))
				return BIT(i);
			i++;
		}

		if (mtk_ddp_path_available(data->third_path, data->third_len,
					   priv_n->comp_node)) {
			if (mtk_ddp_comp_find(dev, data->third_path,
					      data->third_len,
					      priv_n->ddp_comp))
				return BIT(i);
			i++;
		}
	}

	ret = mtk_ddp_comp_find_in_route(dev,
					 private->data->conn_routes,
					 private->data->num_conn_routes,
					 private->ddp_comp);

	if (ret < 0)
		DRM_INFO("Failed to find comp in ddp table, ret = %d\n", ret);

	return ret;
}

static void mtk_ddp_comp_put_device(void *_dev)
{
	struct device *dev = _dev;

	put_device(dev);
}

static const struct mtk_dsc_data mt6789_dsc_data = {
	.con = DSC_UFOE_SEL,
	.mode = 0x101,
	.cfg = 0x22,
	.obuf = 0x800002d9,
	.shadow_mask = GENMASK(6, 5),
	.shadow = BIT(6),
};

int mtk_ddp_comp_init(struct device *dev, struct device_node *node, struct mtk_ddp_comp *comp,
		      unsigned int comp_id)
{
	struct platform_device *comp_pdev;

	if (comp_id >= DDP_COMPONENT_DRM_ID_MAX)
		return -EINVAL;

	comp->id = comp_id;
	comp->funcs = mtk_ddp_matches[comp_id].funcs;
	/* Not all drm components have a DTS device node, such as ovl_adaptor,
	 * which is the drm bring up sub driver
	 */
	if (!node)
		return 0;

	comp_pdev = of_find_device_by_node(node);
	if (!comp_pdev) {
		DRM_INFO("Waiting for device %s\n", node->full_name);
		return -EPROBE_DEFER;
	}
	comp->dev = &comp_pdev->dev;

	return devm_add_action_or_reset(dev, mtk_ddp_comp_put_device, comp->dev);
}

/*
 * DITHER, DSC, OD, POSTMASK and UFOE are programmed through the DDP component
 * ops in this file. This driver owns their devices: it maps their registers,
 * takes their clock and enables runtime PM. Their nodes are in the display
 * power domain, so they must not stay unbound either: that would keep the
 * power controller's sync_state() from running.
 */
static int mtk_ddp_comp_drv_bind(struct device *dev, struct device *master,
				 void *data)
{
	return 0;
}

static void mtk_ddp_comp_drv_unbind(struct device *dev, struct device *master,
				    void *data)
{
}

static const struct component_ops mtk_ddp_comp_component_ops = {
	.bind = mtk_ddp_comp_drv_bind,
	.unbind = mtk_ddp_comp_drv_unbind,
};

static int mtk_ddp_comp_drv_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_ddp_comp_dev *priv;
	int ret;

	priv = devm_kzalloc_obj(dev, *priv);
	if (!priv)
		return -ENOMEM;

	priv->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->regs))
		return dev_err_probe(dev, PTR_ERR(priv->regs),
				     "failed to map registers\n");

	priv->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(priv->clk))
		return dev_err_probe(dev, PTR_ERR(priv->clk),
				     "failed to get clock\n");

	/* DSC encoder data, for the DSC blocks that encode */
	priv->dsc = of_device_get_match_data(dev);

#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	ret = cmdq_dev_get_client_reg(dev, &priv->cmdq_reg, 0);
	if (ret)
		dev_dbg(dev, "get mediatek,gce-client-reg fail!\n");
#endif

	platform_set_drvdata(pdev, priv);

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	ret = component_add(dev, &mtk_ddp_comp_component_ops);
	if (ret)
		return dev_err_probe(dev, ret, "failed to add component\n");

	return 0;
}

static void mtk_ddp_comp_drv_remove(struct platform_device *pdev)
{
	component_del(&pdev->dev, &mtk_ddp_comp_component_ops);
}

static const struct of_device_id mtk_ddp_comp_driver_dt_match[] = {
	{ .compatible = "mediatek,mt8167-disp-dither" },
	{ .compatible = "mediatek,mt8183-disp-dither" },
	{ .compatible = "mediatek,mt6789-disp-dsc", .data = &mt6789_dsc_data },
	{ .compatible = "mediatek,mt8195-disp-dsc" },
	{ .compatible = "mediatek,mt8173-disp-od" },
	{ .compatible = "mediatek,mt8192-disp-postmask" },
	{ .compatible = "mediatek,mt8173-disp-ufoe" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mtk_ddp_comp_driver_dt_match);

struct platform_driver mtk_ddp_comp_driver = {
	.probe = mtk_ddp_comp_drv_probe,
	.remove = mtk_ddp_comp_drv_remove,
	.driver = {
		.name = "mediatek-disp-comp",
		.of_match_table = mtk_ddp_comp_driver_dt_match,
	},
};
