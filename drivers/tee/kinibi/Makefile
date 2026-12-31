# SPDX-License-Identifier: GPL-2.0
#
# Makefile for the Trustonic Kinibi FF-A MobiCore driver.
#
# The driver is a single module built only with the FF-A transport.

ccflags-y += -DNDEBUG
ccflags-y += -I$(src)
ccflags-y += -Wno-declaration-after-statement

obj-$(CONFIG_KINIBI_MOBICORE) += kinibi-mobicore.o

kinibi-mobicore-y := \
	admin.o \
	client.o \
	clientlib.o \
	clock.o \
	fastcall.o \
	ffa.o \
	iwp.o \
	logging.o \
	main.o \
	mcp.o \
	mmu.o \
	nq.o \
	session.o \
	teeclientapi.o \
	user.o

ccflags-$(CONFIG_KINIBI_MOBICORE_DEBUG) += -DDEBUG
