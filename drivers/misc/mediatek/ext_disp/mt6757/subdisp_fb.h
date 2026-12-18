/*
 * Copyright (C) 2026 Meizu PRO 7 rear panel bring-up
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 *
 * /dev/subdisp_fb - write full frames to the 240x536 rear AMOLED from any
 * process, with no gralloc/ION/fence machinery. Kernel side of the contract;
 * userspace (subdisp_anim) mirrors these constants, because the recovery
 * daemon is built outside the kernel tree.
 */

#ifndef __SUBDISP_FB_H__
#define __SUBDISP_FB_H__

#include <linux/types.h>
#include <asm/ioctl.h>

#define SUBDISP_FB_NAME		"subdisp_fb"

#define SUBDISP_FB_WIDTH	240
#define SUBDISP_FB_HEIGHT	536
#define SUBDISP_FB_STRIDE	240	/* pixels */
#define SUBDISP_FB_BPP_MAX	4
#define SUBDISP_FB_BUF_BYTES	(SUBDISP_FB_STRIDE * SUBDISP_FB_HEIGHT * SUBDISP_FB_BPP_MAX)

/* 514560 bytes: fits in 128 pages, one call to __get_free_pages() */
#define SUBDISP_FB_BUF_ORDER	7

enum subdisp_fmt {
	SUBDISP_FMT_RGB565 = 0,
	SUBDISP_FMT_BGRA8888 = 1,
	SUBDISP_FMT_RGBA8888 = 2,
};

#define SUBDISP_FRAME_BYTES(fmt)					\
	((fmt) == SUBDISP_FMT_RGB565 ?					\
	 SUBDISP_FB_STRIDE * SUBDISP_FB_HEIGHT * 2 :			\
	 SUBDISP_FB_STRIDE * SUBDISP_FB_HEIGHT * 4)

/* state bits reported by SUBDISP_IOCTL_GET_INFO */
#define SUBDISP_STATE_UP	(1 << 0)	/* ext path initialised */
#define SUBDISP_STATE_MVA	(1 << 1)	/* buffer is M4U mapped */
#define SUBDISP_STATE_CMDQ	(1 << 2)	/* ext path uses cmdq */
#define SUBDISP_STATE_RDMA	(1 << 3)	/* single layer went through RDMA1 */

struct subdisp_info {
	__u32 width;
	__u32 height;
	__u32 stride;
	__u32 fmt;		/* enum subdisp_fmt of the current buffer */
	__u32 present;		/* frames submitted since boot */
	__u32 state;		/* SUBDISP_STATE_* */
	__u32 backlight;
	__u32 dst_module;
	__u32 session;
	__u32 reserved;
};

#define SUBDISP_IOCTL_MAGIC	'S'

#define SUBDISP_IOCTL_GET_INFO	_IOR(SUBDISP_IOCTL_MAGIC, 1, struct subdisp_info)
#define SUBDISP_IOCTL_SET_FMT	_IOW(SUBDISP_IOCTL_MAGIC, 2, __u32)
#define SUBDISP_IOCTL_SET_BL	_IOW(SUBDISP_IOCTL_MAGIC, 3, __u32)
#define SUBDISP_IOCTL_SET_CMDQ	_IOW(SUBDISP_IOCTL_MAGIC, 4, __u32)
#define SUBDISP_IOCTL_SET_M4U	_IOW(SUBDISP_IOCTL_MAGIC, 5, __u32)
#define SUBDISP_IOCTL_PRESENT	_IO(SUBDISP_IOCTL_MAGIC, 6)
#define SUBDISP_IOCTL_ENABLE	_IO(SUBDISP_IOCTL_MAGIC, 7)
#define SUBDISP_IOCTL_DISABLE	_IO(SUBDISP_IOCTL_MAGIC, 8)

#endif /* __SUBDISP_FB_H__ */
