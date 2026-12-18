/*
 * Meizu PRO 7 /proc/lk_info driver.
 *
 * Parses the 308-byte /chosen/atag,lk_info blob passed by Meizu LK and
 * exports /proc/lk_info/{lk_version,lk_mode,hw_version,sw_version,sn,psn,
 * rtx,lcd_id,lcd_density,sub_lcd_id,sub_lcd_density,colortype} and
 * /proc/bootloader_unlock, matching stock Flyme kernel layout
 * (proc_lk_info_init @ 0xffffffc00116714c).
 *
 * Stock Flyme /init reads /proc/lk_info/lcd_id to set ro.meizu.tptype
 * and ro.meizu.tpid (required by DisplayPowerController), plus hardware
 * dpi / psn / version properties.
 */

#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <linux/string.h>

#define MEIZU_LK_INFO_SIZE 0x134 /* 308 bytes */

struct meizu_lk_info {
	u32 lk_mode;            /* 0x000 */
	u32 hw_version;         /* 0x004 */
	u32 sw_version;         /* 0x008 */
	char lk_version[16];    /* 0x00c */
	char sn[64];            /* 0x01c */
	char psn[128];          /* 0x05c */
	char colortype[48];     /* 0x0dc */
	u32 rtx;                /* 0x10c */
	u32 lcd_id;             /* 0x110 */
	u32 lcd_density;        /* 0x114 */
	u32 sub_lcd_id;         /* 0x118 */
	u32 sub_lcd_density;    /* 0x11c */
	u32 bootloader_unlock;  /* 0x120 */
	u32 reserved[4];        /* 0x124..0x134 */
} __packed;

static struct meizu_lk_info g_lk_info;

static int lk_version_show(struct seq_file *m, void *v)
{
	seq_printf(m, "%s\n", g_lk_info.lk_version);
	return 0;
}

static int lk_mode_show(struct seq_file *m, void *v)
{
	seq_printf(m, "0x%x\n", g_lk_info.lk_mode);
	return 0;
}

static int hw_version_show(struct seq_file *m, void *v)
{
	seq_printf(m, "0x%x\n", g_lk_info.hw_version);
	return 0;
}

static int sw_version_show(struct seq_file *m, void *v)
{
	seq_printf(m, "0x%X\n", g_lk_info.sw_version);
	return 0;
}

static int sn_show(struct seq_file *m, void *v)
{
	seq_printf(m, "%s\n", g_lk_info.sn);
	return 0;
}

static int psn_show(struct seq_file *m, void *v)
{
	seq_printf(m, "%s\n", g_lk_info.psn);
	return 0;
}

static int rtx_show(struct seq_file *m, void *v)
{
	seq_printf(m, "%d\n", g_lk_info.rtx);
	return 0;
}

static int lcd_id_show(struct seq_file *m, void *v)
{
	seq_printf(m, "0x%x\n", g_lk_info.lcd_id);
	return 0;
}

static int lcd_density_show(struct seq_file *m, void *v)
{
	seq_printf(m, "%d\n", g_lk_info.lcd_density);
	return 0;
}

static int sub_lcd_id_show(struct seq_file *m, void *v)
{
	seq_printf(m, "0x%x\n", g_lk_info.sub_lcd_id);
	return 0;
}

static int sub_lcd_density_show(struct seq_file *m, void *v)
{
	seq_printf(m, "%d\n", g_lk_info.sub_lcd_density);
	return 0;
}

static int colortype_show(struct seq_file *m, void *v)
{
	seq_printf(m, "%s\n", g_lk_info.colortype);
	return 0;
}

static int bootloader_unlock_show(struct seq_file *m, void *v)
{
	seq_printf(m, "0x%x\n", g_lk_info.bootloader_unlock);
	return 0;
}

#define DEFINE_LK_PROC(name) \
static int name##_open(struct inode *inode, struct file *file) \
{ \
	return single_open(file, name##_show, NULL); \
} \
static const struct file_operations name##_fops = { \
	.owner   = THIS_MODULE, \
	.open    = name##_open, \
	.read    = seq_read, \
	.llseek  = seq_lseek, \
	.release = single_release, \
}

DEFINE_LK_PROC(lk_version);
DEFINE_LK_PROC(lk_mode);
DEFINE_LK_PROC(hw_version);
DEFINE_LK_PROC(sw_version);
DEFINE_LK_PROC(sn);
DEFINE_LK_PROC(psn);
DEFINE_LK_PROC(rtx);
DEFINE_LK_PROC(lcd_id);
DEFINE_LK_PROC(lcd_density);
DEFINE_LK_PROC(sub_lcd_id);
DEFINE_LK_PROC(sub_lcd_density);
DEFINE_LK_PROC(colortype);
DEFINE_LK_PROC(bootloader_unlock);

static const struct {
	const char *name;
	const struct file_operations *fops;
} lk_info_entries[] = {
	{ "lk_version",      &lk_version_fops },
	{ "lk_mode",         &lk_mode_fops },
	{ "hw_version",      &hw_version_fops },
	{ "sw_version",      &sw_version_fops },
	{ "sn",              &sn_fops },
	{ "psn",             &psn_fops },
	{ "rtx",             &rtx_fops },
	{ "lcd_id",          &lcd_id_fops },
	{ "lcd_density",     &lcd_density_fops },
	{ "sub_lcd_id",      &sub_lcd_id_fops },
	{ "sub_lcd_density", &sub_lcd_density_fops },
	{ "colortype",       &colortype_fops },
};

static int __init meizu_lk_info_init(void)
{
	struct device_node *chosen;
	const void *prop;
	struct proc_dir_entry *dir;
	int len = 0;
	size_t i;

	BUILD_BUG_ON(sizeof(struct meizu_lk_info) != MEIZU_LK_INFO_SIZE);

	chosen = of_find_node_by_path("/chosen");
	if (chosen) {
		prop = of_get_property(chosen, "atag,lk_info", &len);
		if (prop && len > 0) {
			size_t copy_len = min_t(size_t, (size_t)len, sizeof(g_lk_info));
			memcpy(&g_lk_info, prop, copy_len);
			g_lk_info.lk_version[sizeof(g_lk_info.lk_version) - 1] = '\0';
			g_lk_info.sn[sizeof(g_lk_info.sn) - 1] = '\0';
			g_lk_info.psn[sizeof(g_lk_info.psn) - 1] = '\0';
			g_lk_info.colortype[sizeof(g_lk_info.colortype) - 1] = '\0';
			pr_info("meizu_lk_info: loaded %zu/%d bytes (lcd_id=0x%x dpi=%u sub_dpi=%u color=%s)\n",
				copy_len, len, g_lk_info.lcd_id, g_lk_info.lcd_density,
				g_lk_info.sub_lcd_density, g_lk_info.colortype);
		} else {
			pr_warn("meizu_lk_info: /chosen/atag,lk_info missing\n");
		}
		of_node_put(chosen);
	}

	proc_create("bootloader_unlock", 0444, NULL, &bootloader_unlock_fops);

	dir = proc_mkdir("lk_info", NULL);
	if (!dir) {
		pr_err("meizu_lk_info: failed to create /proc/lk_info\n");
		return -ENOMEM;
	}

	for (i = 0; i < ARRAY_SIZE(lk_info_entries); i++)
		proc_create(lk_info_entries[i].name, 0444, dir, lk_info_entries[i].fops);

	return 0;
}
fs_initcall(meizu_lk_info_init);
