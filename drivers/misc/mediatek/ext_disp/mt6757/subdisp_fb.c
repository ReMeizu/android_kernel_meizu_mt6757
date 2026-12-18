/*
 * Copyright (C) 2026 Meizu PRO 7 rear panel bring-up
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 *
 * /dev/subdisp_fb - the smallest possible writer for the 240x536 rear AMOLED
 * (rm67162_hvga_vdo_m1791 on DSI1).
 *
 * Why this exists: the stock path to that panel is disp_session 0x20001
 * (MAKE_DISP_SESSION(DISP_SESSION_EXTERNAL, DEV_MHL + 1)) through
 * /dev/mtk_disp_mgr, which needs gralloc buffers, ION handles and fences. In
 * recovery none of that is running, but the panel is already lit by LK. This
 * driver keeps one physically contiguous 240x536 frame buffer, maps it into
 * the display SMI port once, and pushes it with
 * ext_disp_frame_cfg_input() + ext_disp_trigger() - the same two calls HWC
 * makes, minus the buffer plumbing. A write() of one full frame presents it.
 */

#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/miscdevice.h>
#include <linux/fs.h>
#include <linux/slab.h>
#include <linux/mm.h>
#include <linux/mutex.h>
#include <linux/uaccess.h>
#include <linux/delay.h>
#include <linux/errno.h>
#include <asm/cacheflush.h>

#include <m4u.h>

#include "disp_session.h"
#include "lcm_drv.h"
#include "disp_lcm.h"
#include "ddp_hal.h"
#include "ddp_manager.h"
#include "cmdq_def.h"
#include "extd_info.h"
#include "external_display.h"
#include "subdisp_fb.h"

#define SUBDISP_TAG	"subdisp_fb: "

#define SUBDISP_SESSION	MAKE_DISP_SESSION(DISP_SESSION_EXTERNAL, DEV_MHL + 1)

struct subdisp_fb_dev {
	struct mutex lock;	/* serialises present() vs write()/mmap writes */
	int open_cnt;
	bool path_up;
	bool panel_inited;
	int fmt;
	u32 frame_bytes;

	unsigned long buf;	/* __get_free_pages() VA, physically contiguous */
	phys_addr_t pa;
	u32 mva;
	bool use_mva;
	m4u_client_t *client;

	bool cmdq;
	u32 present;
	u32 session;

	struct disp_frame_cfg_t *cfg;
};

static struct subdisp_fb_dev g_subdisp;

static int subdisp_cmdq = 1;
module_param_named(cmdq, subdisp_cmdq, int, 0444);
MODULE_PARM_DESC(cmdq, "Drive the ext path with cmdq (1, default) or by CPU (0)");

static int subdisp_m4u = -1;
module_param_named(m4u, subdisp_m4u, int, 0444);
MODULE_PARM_DESC(m4u, "Use M4U mapped buffers: -1 auto, 0 physical, 1 mva");

static int subdisp_fmt = SUBDISP_FMT_RGB565;
module_param_named(fmt, subdisp_fmt, int, 0444);
MODULE_PARM_DESC(fmt, "Default frame format: 0 rgb565, 1 bgra8888, 2 rgba8888");

static int subdisp_bl = -1;
module_param_named(backlight, subdisp_bl, int, 0644);
MODULE_PARM_DESC(backlight, "Sub panel brightness applied on first open, -1 leave alone");

static const char * const subdisp_dst_name[] = {
	"OVL0", "OVL1", "OVL0_2L", "OVL1_2L", "OVL0_VIRTUAL", "RDMA0", "RDMA1",
	"RDMA2", "WDMA0", "WDMA1", "COLOR0", "COLOR1", "CCORR0", "CCORR1",
	"AAL0", "AAL1", "GAMMA0", "GAMMA1", "OD", "DITHER0", "DITHER1", "PATH0",
	"PATH1", "UFOE", "DSC", "SPLIT0", "DPI", "DSI0", "DSI1", "DSIDUAL",
	"PWM0",
};

/* ------------------------------------------------------------------ buffer */

static void subdisp_cache_clean(struct subdisp_fb_dev *d)
{
	if (d->client && d->use_mva)
		m4u_cache_sync(d->client, M4U_PORT_DISP_RDMA1, d->buf,
			       SUBDISP_FB_BUF_BYTES, d->mva,
			       M4U_CACHE_CLEAN_BY_RANGE);
	else
		__flush_dcache_area((void *)d->buf, d->frame_bytes);
}

static void subdisp_free_buffer(struct subdisp_fb_dev *d)
{
	if (d->client && d->use_mva)
		m4u_dealloc_mva(d->client, M4U_PORT_DISP_RDMA1, d->mva);

	if (!IS_ERR_OR_NULL(d->client))
		m4u_destroy_client(d->client);

	d->client = NULL;
	d->mva = 0;

	if (d->buf) {
		free_pages(d->buf, SUBDISP_FB_BUF_ORDER);
		d->buf = 0;
	}
	d->pa = 0;
}

static int subdisp_alloc_buffer(struct subdisp_fb_dev *d)
{
	int ret;

	if (d->buf)
		return 0;

	/* One physically contiguous chunk: the SMI ports want a real PA or an
	 * MVA built from it, and 514560 bytes costs 128 pages.
	 */
	d->buf = __get_free_pages(GFP_KERNEL | __GFP_ZERO, SUBDISP_FB_BUF_ORDER);
	if (!d->buf) {
		pr_err(SUBDISP_TAG "cannot get %u bytes of contiguous memory\n",
		       SUBDISP_FB_BUF_BYTES);
		return -ENOMEM;
	}
	d->pa = virt_to_phys((void *)d->buf);

	if (subdisp_m4u == 0)
		return 0;

	d->client = m4u_create_client();
	if (IS_ERR_OR_NULL(d->client)) {
		d->client = NULL;
		if (subdisp_m4u > 0) {
			pr_err(SUBDISP_TAG "m4u client failed\n");
			subdisp_free_buffer(d);
			return -ENODEV;
		}
		pr_warn(SUBDISP_TAG "no m4u client, falling back to physical addressing\n");
		return 0;
	}

	ret = m4u_alloc_mva(d->client, M4U_PORT_DISP_RDMA1, d->buf, NULL,
			    SUBDISP_FB_BUF_BYTES,
			    M4U_PROT_READ | M4U_PROT_WRITE, 0, &d->mva);
	if (ret || !d->mva) {
		if (subdisp_m4u > 0) {
			pr_err(SUBDISP_TAG "m4u_alloc_mva failed (%d)\n", ret);
			subdisp_free_buffer(d);
			return -ENODEV;
		}
		pr_warn(SUBDISP_TAG "m4u_alloc_mva failed (%d), physical addressing\n",
			ret);
		d->mva = 0;
		return 0;
	}

	d->use_mva = true;
	pr_info(SUBDISP_TAG "frame buffer va=%p pa=0x%llx mva=0x%x (%u bytes)\n",
		(void *)d->buf, (unsigned long long)d->pa, d->mva,
		SUBDISP_FB_BUF_BYTES);

	return 0;
}

/* --------------------------------------------------------------- ext path */

static int subdisp_path_up(struct subdisp_fb_dev *d)
{
	struct disp_lcm_handle *plcm;
	disp_path_handle dp_handle = NULL;
	struct cmdqRecStruct *cmdq_handle = NULL;
	int ret;

	if (d->path_up)
		return 0;

	plcm = ext_disp_lcm_probe(SUBDISP_LCM_NAME);
	if (!plcm) {
		pr_err(SUBDISP_TAG "rear panel LCM missing\n");
		return -ENODEV;
	}

	ret = subdisp_alloc_buffer(d);
	if (ret)
		return ret;

	ext_disp_probe();
	/* Use RDMA1->DSI1 direct memory path (DDP_SCENARIO_SUB_RDMA1_DISP):
	 * bypasses unimplemented/clock-gated COLOR1..DITHER1 in SUB_DISP.
	 */
	ext_disp_path_set_mode(EXTD_RDMA_DPI_MODE, SUBDISP_SESSION);
	ext_disp_switch_cmdq(d->cmdq ? CMDQ_ENABLE : CMDQ_DISABLE);
	ext_disp_set_m4u_mode(d->use_mva ? 1 : 0);

	if (ext_disp_is_alive() == EXTD_DEINIT) {
		ret = ext_disp_init(NULL, SUBDISP_SESSION);
		if (ret) {
			pr_err(SUBDISP_TAG "ext_disp_init failed (%d)\n", ret);
			return ret;
		}
		d->session = SUBDISP_SESSION;
	} else {
		/* Someone (HWC) already owns the path: ride on its session
		 * instead of tearing it down under their feet.
		 */
		d->session = ext_disp_get_sess_id();
		pr_warn(SUBDISP_TAG "ext path already up on session 0x%x\n",
			d->session);
	}

	if (ext_disp_get_handle(&dp_handle, &cmdq_handle) < 0 || !dp_handle) {
		pr_err(SUBDISP_TAG "no dpmgr handle\n");
		return -ENODEV;
	}

	/* DSI1 has to carry the panel's DCS traffic; without this the LCM
	 * keeps ddp_dpi's (compiled out) stubs and brightness/ESD go nowhere.
	 */
	if (plcm->drv)
		dpmgr_set_lcm_utils(dp_handle, plcm->drv);

	/* In recovery / fastboot boot LK leaves the rear AMOLED unpowered.
	 * Run rm67162::lcm_init() once DSI1 PHY/clocks and lcm_utils_dsi1
	 * are up so VCI 2.8V (GPIO108), PMIC VIO 1.8V, GPIO191 reset,
	 * GPIO190 TE, and the 19-cmd Sleep-Out/Display-On sequence run.
	 */
	if (!d->panel_inited) {
		pr_info(SUBDISP_TAG "running disp_lcm_init(plcm, 1) for rear panel\n");
		disp_lcm_init(plcm, 1);
		d->panel_inited = true;
	}

	d->path_up = true;
	pr_info(SUBDISP_TAG "path up: %dx%d session 0x%x dst %s %s\n",
		ext_disp_get_width(), ext_disp_get_height(), d->session,
		subdisp_dst_name[dpmgr_path_get_dst_module(dp_handle) & 0x1f],
		d->use_mva ? "mva" : "physical");

	external_display_setbacklight(subdisp_bl >= 0 ? subdisp_bl : 180);

	return 0;
}

static int subdisp_present(struct subdisp_fb_dev *d)
{
	struct disp_input_config *in;
	int ret = 0;

	mutex_lock(&d->lock);

	memset(d->cfg, 0, sizeof(*d->cfg));
	d->cfg->session_id = d->session;
	d->cfg->setter = SESSION_USER_HWC;
	d->cfg->input_layer_num = 1;

	in = &d->cfg->input_cfg[0];
	in->layer_id = 0;
	in->layer_enable = 1;
	in->buffer_source = DISP_BUFFER_MVA;
	in->src_phy_addr = (void *)(unsigned long)(d->use_mva ? d->mva : (u32)d->pa);
	in->src_base_addr = (void *)d->buf;
	in->src_fmt = (d->fmt == SUBDISP_FMT_RGB565) ? DISP_FORMAT_RGB565 :
		      (d->fmt == SUBDISP_FMT_BGRA8888) ? DISP_FORMAT_BGRA8888 :
		      DISP_FORMAT_RGBA8888;
	in->src_pitch = SUBDISP_FB_STRIDE;
	in->src_width = SUBDISP_FB_WIDTH;
	in->src_height = SUBDISP_FB_HEIGHT;
	in->tgt_width = SUBDISP_FB_WIDTH;
	in->tgt_height = SUBDISP_FB_HEIGHT;
	in->security = DISP_NORMAL_BUFFER;
	in->src_alpha = DISP_ALPHA_ONE;
	in->dst_alpha = DISP_ALPHA_ONE;
	in->next_buff_idx = (__u32)-1;	/* no fence: we always block */
	in->ext_sel_layer = -1;

	ret = ext_disp_frame_cfg_input(d->cfg);
	if (ret) {
		pr_err_ratelimited(SUBDISP_TAG "frame_cfg_input %d\n", ret);
		goto out;
	}

	ret = ext_disp_trigger(1, NULL, 0, d->session);
	if (ret)
		pr_err_ratelimited(SUBDISP_TAG "trigger %d\n", ret);

	d->present++;

 out:
	mutex_unlock(&d->lock);
	return ret;
}

/* ------------------------------------------------------------- file ops */

static int subdisp_set_fmt(struct subdisp_fb_dev *d, u32 fmt)
{
	if (fmt > SUBDISP_FMT_RGBA8888)
		return -EINVAL;

	d->fmt = fmt;
	d->frame_bytes = SUBDISP_FRAME_BYTES(fmt);

	return 0;
}

static int subdisp_open(struct inode *inode, struct file *file)
{
	struct subdisp_fb_dev *d = &g_subdisp;
	int ret;

	mutex_lock(&d->lock);
	ret = subdisp_path_up(d);
	mutex_unlock(&d->lock);
	if (ret)
		return ret;

	d->open_cnt++;
	file->private_data = d;

	return 0;
}

static int subdisp_release(struct inode *inode, struct file *file)
{
	struct subdisp_fb_dev *d = &g_subdisp;

	if (d->open_cnt > 0)
		d->open_cnt--;

	/* The path is deliberately left running: the front panel UI and HWC may
	 * be sharing DDP, and deinit calls would reset DSI1 under them. Use
	 * SUBDISP_IOCTL_DISABLE for an explicit teardown.
	 */
	return 0;
}

static ssize_t subdisp_write(struct file *file, const char __user *ubuf,
			     size_t len, loff_t *ppos)
{
	struct subdisp_fb_dev *d = &g_subdisp;
	int ret;

	if (len == SUBDISP_FRAME_BYTES(SUBDISP_FMT_RGB565))
		subdisp_set_fmt(d, SUBDISP_FMT_RGB565);
	else if (len == SUBDISP_FRAME_BYTES(SUBDISP_FMT_BGRA8888))
		subdisp_set_fmt(d, d->fmt == SUBDISP_FMT_RGBA8888 ?
				SUBDISP_FMT_RGBA8888 : SUBDISP_FMT_BGRA8888);
	else
		return -EINVAL;

	mutex_lock(&d->lock);
	ret = subdisp_path_up(d);
	if (ret) {
		mutex_unlock(&d->lock);
		return ret;
	}
	if (copy_from_user((void *)d->buf, ubuf, len)) {
		mutex_unlock(&d->lock);
		return -EFAULT;
	}
	subdisp_cache_clean(d);
	mutex_unlock(&d->lock);

	ret = subdisp_present(d);

	return ret ? ret : (ssize_t)len;
}

static long subdisp_ioctl(struct file *file, unsigned int cmd,
			  unsigned long arg)
{
	struct subdisp_fb_dev *d = &g_subdisp;
	struct subdisp_info info;
	disp_path_handle dp_handle = NULL;
	struct cmdqRecStruct *cmdq_handle = NULL;
	u32 val;
	int ret = 0;

	switch (cmd) {
	case SUBDISP_IOCTL_GET_INFO:
		memset(&info, 0, sizeof(info));
		info.width = SUBDISP_FB_WIDTH;
		info.height = SUBDISP_FB_HEIGHT;
		info.stride = SUBDISP_FB_STRIDE;
		info.fmt = d->fmt;
		info.present = d->present;
		info.backlight = ext_disp_get_backlight();
		info.session = d->session;
		if (d->path_up)
			info.state |= SUBDISP_STATE_UP;
		if (d->use_mva)
			info.state |= SUBDISP_STATE_MVA;
		if (d->cmdq)
			info.state |= SUBDISP_STATE_CMDQ;
		if (!ext_disp_get_handle(&dp_handle, &cmdq_handle) && dp_handle)
			info.dst_module = dpmgr_path_get_dst_module(dp_handle);
		if (copy_to_user((void __user *)arg, &info, sizeof(info)))
			return -EFAULT;
		break;

	case SUBDISP_IOCTL_SET_FMT:
		if (get_user(val, (u32 __user *)arg))
			return -EFAULT;
		mutex_lock(&d->lock);
		ret = subdisp_set_fmt(d, val);
		mutex_unlock(&d->lock);
		break;

	case SUBDISP_IOCTL_SET_BL:
		if (get_user(val, (u32 __user *)arg))
			return -EFAULT;
		ret = external_display_setbacklight(val);
		break;

	case SUBDISP_IOCTL_SET_CMDQ:
		if (get_user(val, (u32 __user *)arg))
			return -EFAULT;
		if (d->path_up) {
			pr_warn(SUBDISP_TAG "cmdq switch needs a path teardown\n");
			ret = -EBUSY;
			break;
		}
		d->cmdq = val ? true : false;
		break;

	case SUBDISP_IOCTL_SET_M4U:
		if (get_user(val, (u32 __user *)arg))
			return -EFAULT;
		if (d->path_up) {
			pr_warn(SUBDISP_TAG "m4u switch needs a path teardown\n");
			ret = -EBUSY;
			break;
		}
		subdisp_m4u = val ? 1 : 0;
		d->use_mva = val ? true : false;
		break;

	case SUBDISP_IOCTL_PRESENT:
		mutex_lock(&d->lock);
		ret = subdisp_path_up(d);
		if (!ret)
			subdisp_cache_clean(d);
		mutex_unlock(&d->lock);
		if (!ret)
			ret = subdisp_present(d);
		break;

	case SUBDISP_IOCTL_ENABLE:
		mutex_lock(&d->lock);
		ret = subdisp_path_up(d);
		mutex_unlock(&d->lock);
		break;

	case SUBDISP_IOCTL_DISABLE:
		mutex_lock(&d->lock);
		if (d->path_up) {
			ext_disp_deinit(d->session);
			d->path_up = false;
		}
		mutex_unlock(&d->lock);
		break;

	default:
		ret = -ENOTTY;
		break;
	}

	return ret;
}

static int subdisp_mmap(struct file *file, struct vm_area_struct *vma)
{
	struct subdisp_fb_dev *d = &g_subdisp;
	unsigned long size = vma->vm_end - vma->vm_start;
	int ret;

	if (vma->vm_pgoff)
		return -EINVAL;
	if (size > SUBDISP_FB_BUF_BYTES)
		return -EINVAL;

	mutex_lock(&d->lock);
	ret = subdisp_path_up(d);
	mutex_unlock(&d->lock);
	if (ret)
		return ret;

	vma->vm_page_prot = pgprot_writecombine(vma->vm_page_prot);
	vma->vm_flags |= VM_DONTEXPAND | VM_DONTDUMP;

	ret = remap_pfn_range(vma, vma->vm_start, d->pa >> PAGE_SHIFT, size,
			      vma->vm_page_prot);
	if (ret)
		pr_err(SUBDISP_TAG "remap_pfn_range %d\n", ret);

	return ret;
}

static const struct file_operations subdisp_fops = {
	.owner = THIS_MODULE,
	.open = subdisp_open,
	.release = subdisp_release,
	.write = subdisp_write,
	.unlocked_ioctl = subdisp_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = subdisp_ioctl,
#endif
	.mmap = subdisp_mmap,
	.llseek = no_llseek,
};

static struct miscdevice subdisp_miscdev = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = SUBDISP_FB_NAME,
	.fops = &subdisp_fops,
	.mode = 0660,
};

static int __init subdisp_fb_init(void)
{
	struct subdisp_fb_dev *d = &g_subdisp;
	int ret;

	mutex_init(&d->lock);
	d->cmdq = subdisp_cmdq ? true : false;
	d->session = SUBDISP_SESSION;
	subdisp_set_fmt(d, subdisp_fmt);

	d->cfg = kzalloc(sizeof(*d->cfg), GFP_KERNEL);
	if (!d->cfg)
		return -ENOMEM;

	ret = misc_register(&subdisp_miscdev);
	if (ret) {
		pr_err(SUBDISP_TAG "misc_register %d\n", ret);
		kfree(d->cfg);
		return ret;
	}

	pr_info(SUBDISP_TAG "/dev/%s ready (%ux%u, %s, backlight %d)\n",
		SUBDISP_FB_NAME, SUBDISP_FB_WIDTH, SUBDISP_FB_HEIGHT,
		d->cmdq ? "cmdq" : "cpu", subdisp_bl);

	return 0;
}

static void __exit subdisp_fb_exit(void)
{
	struct subdisp_fb_dev *d = &g_subdisp;

	misc_deregister(&subdisp_miscdev);

	mutex_lock(&d->lock);
	if (d->path_up) {
		ext_disp_deinit(d->session);
		d->path_up = false;
	}
	subdisp_free_buffer(d);
	mutex_unlock(&d->lock);

	kfree(d->cfg);
	d->cfg = NULL;
}

module_init(subdisp_fb_init);
module_exit(subdisp_fb_exit);

MODULE_DESCRIPTION("Meizu PRO 7 rear AMOLED simple frame writer");
MODULE_LICENSE("GPL v2");
