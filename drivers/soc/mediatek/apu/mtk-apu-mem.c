// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6878 APU memory reservation helper.
 *
 * The stock stack exposes apu_mem_code / apu_mem_data genpools over APUMMU
 * (drivers/misc/mediatek/apusys/apummu, GPL-2.0). For the initial port we
 * only provide a small coherent-buffer reservation table on the APU device
 * so userspace can exercise allocation and map buffers for validation.
 */
#include <linux/dma-mapping.h>
#include <linux/kernel.h>
#include <linux/list.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/sizes.h>

#include "mtk-apu.h"

static struct mtk_apu_mem_alloc *
mtk_apu_mem_find_locked(struct mtk_apu_dev *apu, u32 handle)
{
	struct mtk_apu_mem_alloc *alloc;

	list_for_each_entry(alloc, &apu->mem_allocs, node)
		if (alloc->handle == handle)
			return alloc;
	return NULL;
}

void mtk_apu_mem_put(struct mtk_apu_mem_alloc *alloc)
{
	if (!alloc)
		return;
	if (refcount_dec_and_test(&alloc->refs)) {
		dma_free_coherent(alloc->dev, alloc->size, alloc->cpu_addr,
				  alloc->dma_addr);
		put_device(alloc->dev);
		kfree(alloc);
	}
}

struct mtk_apu_mem_alloc *mtk_apu_mem_get(struct mtk_apu_dev *apu, u32 handle)
{
	struct mtk_apu_mem_alloc *alloc;

	mutex_lock(&apu->mem_lock);
	alloc = mtk_apu_mem_find_locked(apu, handle);
	if (alloc)
		refcount_inc(&alloc->refs);
	mutex_unlock(&apu->mem_lock);
	return alloc;
}

int mtk_apu_mem_alloc(struct mtk_apu_dev *apu, u64 size, u64 alignment,
		      struct mtk_apu_mem_alloc **out)
{
	struct mtk_apu_mem_alloc *alloc;
	dma_addr_t dma_addr;
	void *cpu_addr;
	u32 handle = 0, candidate;
	int i;

	if (!size || size > SZ_64M)
		return -EINVAL;
	if (alignment && (alignment & (alignment - 1)))
		return -EINVAL;
	if (alignment > PAGE_SIZE)
		return -EINVAL;

	size = PAGE_ALIGN(size);

	mutex_lock(&apu->state_lock);
	if (!READ_ONCE(apu->powered)) {
		mutex_unlock(&apu->state_lock);
		return -ESHUTDOWN;
	}
	mutex_lock(&apu->mem_lock);
	candidate = apu->next_handle;
	for (i = 0; i < APU_MEM_HANDLE_MAX; i++) {
		candidate++;
		if (!candidate || candidate > APU_MEM_HANDLE_MAX)
			candidate = 1;
		if (!mtk_apu_mem_find_locked(apu, candidate)) {
			handle = candidate;
			break;
		}
	}
	if (!handle) {
		mutex_unlock(&apu->mem_lock);
		mutex_unlock(&apu->state_lock);
		return -ENOSPC;
	}

	alloc = kzalloc(sizeof(*alloc), GFP_KERNEL);
	if (!alloc) {
		mutex_unlock(&apu->mem_lock);
		mutex_unlock(&apu->state_lock);
		return -ENOMEM;
	}

	cpu_addr = dma_alloc_coherent(apu->dev, size, &dma_addr, GFP_KERNEL);
	if (!cpu_addr) {
		kfree(alloc);
		mutex_unlock(&apu->mem_lock);
		mutex_unlock(&apu->state_lock);
		return -ENOMEM;
	}
	memset(cpu_addr, 0, size);

	alloc->dev = get_device(apu->dev);
	refcount_set(&alloc->refs, 1);
	atomic_set(&alloc->mmap_count, 0);
	apu->next_handle = handle;
	alloc->handle = handle;
	alloc->size = size;
	alloc->dma_addr = dma_addr;
	alloc->cpu_addr = cpu_addr;
	alloc->mmap_offset = (u64)alloc->handle << PAGE_SHIFT;
	list_add_tail(&alloc->node, &apu->mem_allocs);
	*out = alloc;
	mutex_unlock(&apu->mem_lock);
	mutex_unlock(&apu->state_lock);

	dev_dbg(apu->dev, "reserved handle %u size %llu dma 0x%llx\n",
		alloc->handle, size, (u64)dma_addr);
	return 0;
}

int mtk_apu_mem_free(struct mtk_apu_dev *apu, u32 handle)
{
	struct mtk_apu_mem_alloc *alloc;

	mutex_lock(&apu->mem_lock);
	alloc = mtk_apu_mem_find_locked(apu, handle);
	if (!alloc) {
		mutex_unlock(&apu->mem_lock);
		return -ENOENT;
	}
	/*
	 * Mappings hold their own reference; reject freeing a mapped buffer
	 * so a live VMA can never observe pages returned to the allocator.
	 */
	if (atomic_read(&alloc->mmap_count) ||
	    refcount_read(&alloc->refs) > 1) {
		mutex_unlock(&apu->mem_lock);
		return -EBUSY;
	}
	list_del(&alloc->node);
	mutex_unlock(&apu->mem_lock);

	mtk_apu_mem_put(alloc);
	return 0;
}

void mtk_apu_mem_free_all(struct mtk_apu_dev *apu)
{
	struct mtk_apu_mem_alloc *alloc, *next;

	mutex_lock(&apu->mem_lock);
	list_for_each_entry_safe(alloc, next, &apu->mem_allocs, node) {
		list_del(&alloc->node);
		mtk_apu_mem_put(alloc);
	}
	mutex_unlock(&apu->mem_lock);
}
