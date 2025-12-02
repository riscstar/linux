LBITS := $(shell getconf LONG_BIT)
ifeq ($(LBITS),64)
CCFLAGS += -m64
EXTRA_CFLAGS+=-DSYSTEM_IS_64
else
CCFLAGS += -m32
endif

EXTRA_CFLAGS+=-DTC956X

ifdef CONFIG_TC965X_SPIOV_VF
EXTRA_CFLAGS+=-DTC956X_SRIOV_VF

obj-$(CONFIG_TC956X_NET) := tc956x_vf_pcie_eth.o
tc956x_vf_pcie_eth-y := tc956xmac_main.o tc956xmac_ethtool.o \
	      mmc_core.o tc956xmac_hwtstamp.o tc956xmac_ptp.o \
	      hwif.o  tc956xmac_tc.o dwxgmac2_core.o \
	      dwxgmac2_descs.o dwxgmac2_dma.o tc956x_pci.o \
	      tc956x_vf_mbx_wrapper.o tc956x_msigen.o \
	      tc956x_vf_rsc_mng.o tc956x_vf_mbx.o \
	      tc956x_pcie_logstat.o

else

EXTRA_CFLAGS+=-DTC956X_SRIOV_PF
pf = 1

obj-$(CONFIG_TC956X_NET) := tc956x_pcie_eth.o
tc956x_pcie_eth-y := tc956xmac_main.o tc956xmac_ethtool.o tc956xmac_mdio.o \
	      mmc_core.o tc956xmac_hwtstamp.o tc956xmac_ptp.o tc956x_xpcs.o tc956x_pma.o \
	      hwif.o  tc956xmac_tc.o dwxgmac2_core.o \
	      dwxgmac2_descs.o dwxgmac2_dma.o tc956x_pci.o \
	      tc956x_msigen.o \
	      tc956x_pcie_logstat.o tc956x_pf_rsc_mng.o \

ifeq ($(pf), 1)
	tc956x_pcie_eth-y += tc956x_pf_mbx_wrapper.o tc956x_pf_rsc_mng.o tc956x_pf_mbx.o
else ifeq ($(cpe), 1)
EXTRA_CFLAGS+=-DTC956X_CPE_CONFIG
else ifeq ($(port_bridge), 1)
EXTRA_CFLAGS+=-DTC956X_ENABLE_MAC2MAC_BRIDGE
else
EXTRA_CFLAGS+=-DTC956X_AUTOMOTIVE_CONFIG
endif

ifeq ($(DMA_OFFLOAD), 1)
	tc956x_pcie_eth-y += tc956x_ipa_intf.o
endif

ifdef CONFIG_TC956X_MAC_SELFTESTS
	tc956x_pcie_eth-y += tc956xmac_selftests.o
endif

# Qualcomm platform support
tc956x_pcie_eth-y += tc956x_qcom.o tc956x_gpio.o

endif

ccflags-y := $(EXTRA_CFLAGS) -Wmissing-prototypes
