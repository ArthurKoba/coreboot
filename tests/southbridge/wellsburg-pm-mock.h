/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef TEST_WELLSBURG_PM_MOCK_H
#define TEST_WELLSBURG_PM_MOCK_H

/* Replace only the PCI, MMIO and port access boundary. */
#include <device/pci_type.h>
#define _PCI_IO_CFG_H
#define __ARCH_IO_H__
#define __ARCH_MMIO_H__
#define PCI_IO_CONFIG_INDEX 0xcf8

uint8_t pci_io_read_config8(pci_devfn_t dev, uint16_t reg);
uint16_t pci_io_read_config16(pci_devfn_t dev, uint16_t reg);
uint32_t pci_io_read_config32(pci_devfn_t dev, uint16_t reg);
void pci_io_write_config8(pci_devfn_t dev, uint16_t reg, uint8_t value);
void pci_io_write_config16(pci_devfn_t dev, uint16_t reg, uint16_t value);
void pci_io_write_config32(pci_devfn_t dev, uint16_t reg, uint32_t value);
uint32_t read32(const volatile void *addr);
void write32(volatile void *addr, uint32_t value);
#define pci_s_read_config8 pci_io_read_config8
#define pci_s_read_config16 pci_io_read_config16
#define pci_s_read_config32 pci_io_read_config32
#define pci_s_write_config8 pci_io_write_config8
#define pci_s_write_config16 pci_io_write_config16
#define pci_s_write_config32 pci_io_write_config32
uint8_t inb(uint16_t port);
uint16_t inw(uint16_t port);
void outb(uint8_t value, uint16_t port);
void outw(uint16_t value, uint16_t port);
uint32_t inl(uint16_t port);
void outl(uint32_t value, uint16_t port);

#endif
