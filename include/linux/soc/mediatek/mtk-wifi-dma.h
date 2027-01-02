/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MediaTek stock-bootloader WiFi restricted DMA pool support
 */

#ifndef __SOC_MEDIATEK_MTK_WIFI_DMA_H
#define __SOC_MEDIATEK_MTK_WIFI_DMA_H

struct device;

#if IS_ENABLED(CONFIG_MTK_WIFI_DMA_POOL)
int mtk_wifi_dma_pool_attach(struct device *dev);
#else
static inline int mtk_wifi_dma_pool_attach(struct device *dev)
{
	return 0;
}
#endif

#endif /* __SOC_MEDIATEK_MTK_WIFI_DMA_H */
