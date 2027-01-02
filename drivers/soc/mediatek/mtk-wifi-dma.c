// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek stock-bootloader WiFi restricted DMA pool support
 *
 * The stock MediaTek bootloader hands the WiFi WFDMA DMA carveout over as
 * a no-map "shared-dma-pool" reserved-memory node named with
 * "wifi-reserve-memory" and attaches it to the WiFi device as memory-region.
 * The CONNSYS EMI MPU only lets the WFDMA reach that carveout, so the kernel
 * has to keep it linearly mapped and use it as a restricted DMA pool.  The
 * bootloader contract is MediaTek-specific, so the quirk lives here rather
 * than in drivers/of or the generic swiotlb code.
 */

#include <linux/device.h>
#include <linux/errno.h>
#include <linux/init.h>
#include <linux/libfdt.h>
#include <linux/memblock.h>
#include <linux/of.h>
#include <linux/of_fdt.h>
#include <linux/of_reserved_mem.h>
#include <linux/string.h>
#include <linux/swiotlb.h>
#include <linux/soc/mediatek/mtk-wifi-dma.h>

static bool __init mtk_wifi_dma_soc_supported_fdt(void)
{
	int root = fdt_path_offset(initial_boot_params, "/");

	return root >= 0 && of_flat_dt_is_compatible(root, "mediatek,mt6878");
}

static bool __init mtk_wifi_dma_fdt_node(unsigned long node)
{
	const char *name;

	if (!mtk_wifi_dma_soc_supported_fdt())
		return false;

	if (!of_flat_dt_is_compatible(node, "shared-dma-pool"))
		return false;

	if (of_get_flat_dt_prop(node, "reusable", NULL) ||
	    of_get_flat_dt_prop(node, "linux,cma-default", NULL) ||
	    of_get_flat_dt_prop(node, "linux,dma-default", NULL))
		return false;

	name = fdt_get_name(initial_boot_params, node, NULL);

	return name && strstr(name, "wifi-reserve-memory");
}

/*
 * Called during the early reserved-memory scan, before paging_init().
 * Keeping the LK WiFi pool out of no-map lets the linear map cover it so
 * swiotlb can use the carveout as a bounce buffer pool.
 */
static int __init mtk_wifi_dma_fixup(unsigned long node, phys_addr_t base,
				     phys_addr_t size)
{
	if (!mtk_wifi_dma_fdt_node(node))
		return -ENODEV;

	memblock_clear_nomap(base, size);
	memblock_reserve(base, size);

	return 0;
}

static int __init mtk_wifi_dma_setup(unsigned long node,
				     struct reserved_mem *rmem)
{
	if (!mtk_wifi_dma_fdt_node(node))
		return -ENODEV;

	return 0;
}

static int mtk_wifi_dma_device_init(struct reserved_mem *rmem,
				    struct device *dev);
static void mtk_wifi_dma_device_release(struct reserved_mem *rmem,
					struct device *dev);

static const struct reserved_mem_ops mtk_wifi_dma_ops = {
	.node_fixup = mtk_wifi_dma_fixup,
	.node_init = mtk_wifi_dma_setup,
	.device_init = mtk_wifi_dma_device_init,
	.device_release = mtk_wifi_dma_device_release,
};

RESERVEDMEM_OF_DECLARE(mtk_wifi_dma, "shared-dma-pool", &mtk_wifi_dma_ops);

static int mtk_wifi_dma_device_init(struct reserved_mem *rmem,
				    struct device *dev)
{
	const struct reserved_mem_ops *ops = swiotlb_reserved_mem_ops();

	if (rmem->ops != &mtk_wifi_dma_ops)
		return -EBUSY;
	if (!ops || !ops->device_init)
		return -ENODEV;

	return ops->device_init(rmem, dev);
}

static void mtk_wifi_dma_device_release(struct reserved_mem *rmem,
					struct device *dev)
{
	const struct reserved_mem_ops *ops = swiotlb_reserved_mem_ops();

	if (ops && ops->device_release)
		ops->device_release(rmem, dev);
}

static bool mtk_wifi_dma_soc_supported(void)
{
	return of_root && of_device_is_compatible(of_root, "mediatek,mt6878");
}

static bool mtk_wifi_dma_node(struct device_node *np)
{
	return mtk_wifi_dma_soc_supported() &&
	       of_device_is_compatible(np, "shared-dma-pool") &&
	       !of_property_read_bool(np, "reusable") &&
	       !of_property_read_bool(np, "linux,cma-default") &&
	       !of_property_read_bool(np, "linux,dma-default") &&
	       np->name && strstr(np->name, "wifi-reserve-memory");
}

int mtk_wifi_dma_pool_attach(struct device *dev)
{
	struct device_node *np;
	struct reserved_mem *rmem;
	int ret;

	np = of_parse_phandle(dev->of_node, "memory-region", 0);
	if (!np)
		return 0;

	if (!mtk_wifi_dma_node(np) || !of_device_is_available(np)) {
		of_node_put(np);
		return 0;
	}

	rmem = of_reserved_mem_lookup(np);
	of_node_put(np);
	if (!rmem)
		return -ENOENT;

	/*
	 * The generic "shared-dma-pool" handler is earlier in the reservedmem
	 * table and may have claimed the node with the coherent DMA ops.  Only
	 * take it over while nothing has initialized rmem->priv yet, so the
	 * swiotlb restricted-pool init cannot misinterpret another type.
	 */
	if (rmem->ops != &mtk_wifi_dma_ops) {
		if (rmem->priv) {
			dev_warn(dev, "WiFi DMA pool was already initialized\n");
			return -EBUSY;
		}
		rmem->ops = &mtk_wifi_dma_ops;
	}

	ret = devm_of_reserved_mem_device_init(dev);
	if (ret)
		dev_warn(dev, "failed to attach MediaTek WiFi DMA pool: %d\n",
			 ret);

	return ret;
}
EXPORT_SYMBOL_GPL(mtk_wifi_dma_pool_attach);
