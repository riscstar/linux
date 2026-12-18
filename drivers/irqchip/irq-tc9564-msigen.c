// SPDX-License-Identifier: GPL-2.0-only

#include <linux/clk.h>
#include <linux/irqchip/chained_irq.h>
#include <linux/irqdesc.h>
#include <linux/irqdomain.h>
#include <linux/irq.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pci.h>
#include <linux/platform_device.h>
#include <linux/reset.h>

/*
 * The MSIGEN interrupt controller collects events within the
 * TC9564 chip and signals them as MSIs to the host.  Each of
 * the two PCI functions within the TC9564 has an MSIGEN unit.
 *
 * The TC9564 is a fairly complex chip that attaches to a host
 * via the upstream port of a PCIe switch it implements.  That
 * switch has three downstream ports, and one of those has an
 * embedded PCI endpoint.  The PCI endpoint implements two PCI
 * functions, and a 10 Gbps-capable XGMAC interface is attached
 * to each.
 *
 * PCIe BARs provide access to registers that manage these
 * internal functions.  The SoC is modeled using a PCI endpoint
 * bus in devicetree.  IP blocks (like MSIGEN) are then bound
 * to platform drivers that do MMIO via the PCI BARs.  A PCI
 * endpoint device is the parent of each endpoint bus, and
 * the grandparent of the devices attached to that bus.
 */

/* 23 actual IRQs; IRQ bits 22 and 23 are reserved */
#define MSIGEN_HWIRQ_COUNT		25

#define MSIGEN_MSI_OUT_EN_OFFSET	0x0000
#define MSIGEN_MSI_MASK_CLR_OFFSET	0x000c
#define MSI_MASK_VALUE			BIT(0)
#define MSIGEN_INT_STS_OFFSET		0x0010

/**
 * struct tc9564_msigen - Context for MSIGEN IRQ domain
 * @ioaddr:	Pointer to mapped MSIGEN memory
 * @irq:	IRQ number for MSIGEN
 */
struct tc9564_msigen {
	void __iomem	*ioaddr;
	unsigned int	irq;
};

#ifdef CONFIG_SMP
/* Mask the IRQ in case it gets redirected; it will be unmasked once handled */
static void tc9564_irq_pre_redirect(struct irq_data *data)
{
	irq_gc_mask_clr_bit(data);
}
#endif

static int tc9564_msigen_irq_chip_init(struct irq_chip_generic *gc)
{
	struct tc9564_msigen *msigen = gc->domain->host_data;

	gc->reg_base = msigen->ioaddr;
	gc->chip_types[0].regs.mask = MSIGEN_MSI_OUT_EN_OFFSET;
	gc->chip_types[0].chip.irq_mask = irq_gc_mask_clr_bit;
	gc->chip_types[0].chip.irq_unmask = irq_gc_mask_set_bit;
#ifdef CONFIG_SMP
	gc->chip_types[0].chip.irq_pre_redirect = tc9564_irq_pre_redirect;
#endif
	/* Disable all interrupts */
	irq_reg_writel(gc, 0, MSIGEN_MSI_OUT_EN_OFFSET);

	return 0;
}

static void tc9564_msigen_irq_chip_exit(struct irq_chip_generic *gc)
{
	irq_reg_writel(gc, 0, MSIGEN_MSI_OUT_EN_OFFSET);
}

static void tc9564_msigen_irq_handler(struct irq_desc *desc)
{
	struct irq_domain *irq_domain = irq_desc_get_handler_data(desc);
	struct irq_chip *chip = irq_desc_get_chip(desc);
	struct irq_chip_generic *gc;
	unsigned long status;
	unsigned long hwirq;

	gc = irq_get_domain_generic_chip(irq_domain, 0);

	guard_chained_irq(chip, desc);

	status = irq_reg_readl(gc, MSIGEN_INT_STS_OFFSET);
	for_each_set_bit(hwirq, &status, MSIGEN_HWIRQ_COUNT)
		generic_handle_demux_domain_irq(irq_domain, hwirq);

	/*
	 * Unmask the MSI vector.  If any interrupts are still asserted
	 * then this will cause the MSI to be regenerated.
	 */
	irq_reg_writel(gc, MSI_MASK_VALUE, MSIGEN_MSI_MASK_CLR_OFFSET);
}

static int tc9564_msigen_irq_domain_init(struct irq_domain *irq_domain)
{
	struct tc9564_msigen *msigen = irq_domain->host_data;

	irq_set_chained_handler_and_data(msigen->irq, tc9564_msigen_irq_handler, irq_domain);
	return 0;
}

static void tc9564_msigen_irq_domain_exit(struct irq_domain *irq_domain)
{
	struct tc9564_msigen *msigen = irq_domain->host_data;
	unsigned int irq = msigen->irq;

	irq_set_chained_handler_and_data(irq, NULL, NULL);
	synchronize_irq(irq);
}

/*
 * This device sits on a PCI endpoint bus.  We know the device is a
 * descendent of a PCI function, but it is not one of its direct
 * children.  Follow parent links up until we find the PCI device
 * ancestor.
 */
static struct pci_dev *tc9564_msigen_find_pci_dev(struct device *dev)
{
	struct device *ancestor;

	for (ancestor = dev->parent; ancestor; ancestor = ancestor->parent) {
		if (dev_is_pci(ancestor)) {
			/* We currently only support physical functions */
			if (!dev_is_pf(ancestor))
				return ERR_PTR(-EINVAL);

			return to_pci_dev(ancestor);
		}
	}

	return ERR_PTR(-ENXIO);
}

static void tc9564_msigen_free_irq_vectors(void *pci_dev)
{
	pci_free_irq_vectors(pci_dev);
}

static int tc9564_msigen_probe(struct platform_device *pdev)
{
	struct irq_domain_chip_generic_info dgc_info = {
		.name		= "tc9564-msigen",
		.handler	= handle_level_irq,
		.irqs_per_chip	= MSIGEN_HWIRQ_COUNT,
		.num_ct		= 1,
		.init		= tc9564_msigen_irq_chip_init,
		.exit		= tc9564_msigen_irq_chip_exit,
	};
	struct irq_domain_info info = {
		.fwnode		= of_fwnode_handle(pdev->dev.of_node),
		.domain_flags	= IRQ_DOMAIN_FLAG_DESTROY_GC,
		.size		= MSIGEN_HWIRQ_COUNT,
		.hwirq_max	= MSIGEN_HWIRQ_COUNT,
		.ops		= &irq_generic_chip_ops,
		.dgc_info	= &dgc_info,
		.init		= tc9564_msigen_irq_domain_init,
		.exit		= tc9564_msigen_irq_domain_exit,
	};
	struct device *dev = &pdev->dev;
	struct irq_domain *irq_domain;
	struct tc9564_msigen *msigen;
	struct reset_control *reset;
	struct pci_dev *pci_dev;
	struct resource *res;
	struct clk *clk;
	int ret;

	pci_dev = tc9564_msigen_find_pci_dev(dev);
	if (IS_ERR(pci_dev))
		return dev_err_probe(dev, PTR_ERR(pci_dev), "failed to find PCI device\n");

	msigen = devm_kzalloc(dev, sizeof(*msigen), GFP_KERNEL);
	if (!msigen)
		return -ENOMEM;

	msigen->ioaddr = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(msigen->ioaddr))
		return dev_err_probe(dev, PTR_ERR(msigen->ioaddr), "failed to map registers\n");

	log_mmio_register_range(msigen->ioaddr, resource_size(res),
				res->start == 0xf100 ? "sfr-msigen1" : "sfr-msigen0");

	clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "failed to get/enable clock\n");

	reset = devm_reset_control_get_shared_deasserted(dev, NULL);
	if (IS_ERR(reset))
		return dev_err_probe(dev, PTR_ERR(reset), "failed to get/deassert reset\n");

	ret = pci_alloc_irq_vectors(pci_dev, 1, 1, PCI_IRQ_MSI);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to alloc irq vector\n");

	ret = devm_add_action_or_reset(dev, tc9564_msigen_free_irq_vectors, pci_dev);
	if (ret)
		return ret;

	msigen->irq = pci_irq_vector(pci_dev, 0);
	info.host_data = msigen;

	irq_domain = devm_irq_domain_instantiate(dev, &info);
	if (IS_ERR(irq_domain))
		return dev_err_probe(dev, PTR_ERR(irq_domain),
				     "failed to instantiate IRQ domain\n");

	return 0;
}

static const struct of_device_id tc9564_msigen_of_match[] = {
	{ .compatible	= "toshiba,tc9564-msigen" },
	{ }
};
MODULE_DEVICE_TABLE(of, tc9564_msigen_of_match);

static struct platform_driver tc9564_msigen_driver = {
	.probe	= tc9564_msigen_probe,
	.driver	= {
		.name		= KBUILD_MODNAME,
		.of_match_table	= tc9564_msigen_of_match,
	},
};
module_platform_driver(tc9564_msigen_driver);

MODULE_AUTHOR("Daniel Thompson <danielt@kernel.org>");
MODULE_DESCRIPTION("TC9564 MSIGEN IRQ Controller Driver");
MODULE_LICENSE("GPL");
