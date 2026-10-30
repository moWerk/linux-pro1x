// SPDX-License-Identifier: GPL-2.0-only
/*
 * Tell a remote processor over SMP2P whether the application processor is
 * awake. The ADSP's sensor framework (SEE) holds back what it would send
 * while the bit is clear, and raises its own bit to wake the system when a
 * wake-up sensor needs it. From the Qualcomm downstream smp2p_sleepstate
 * driver.
 *
 * Copyright (c) 2014-2019, The Linux Foundation. All rights reserved.
 */
#include <linux/interrupt.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/soc/qcom/smem_state.h>
#include <linux/suspend.h>

/* Downstream sets bit 12 whatever the cell says; the SEE reads that one. */
#define AWAKE_BIT	BIT(12)

struct sleepstate {
	struct qcom_smem_state *state;
	struct wakeup_source *ws;
	struct notifier_block nb;
};

static int sleepstate_pm_notifier(struct notifier_block *nb,
				  unsigned long event, void *unused)
{
	struct sleepstate *ss = container_of(nb, struct sleepstate, nb);

	switch (event) {
	case PM_SUSPEND_PREPARE:
		qcom_smem_state_update_bits(ss->state, AWAKE_BIT, 0);
		break;
	case PM_POST_SUSPEND:
		qcom_smem_state_update_bits(ss->state, AWAKE_BIT, AWAKE_BIT);
		break;
	}

	return NOTIFY_DONE;
}

static irqreturn_t sleepstate_irq(int irq, void *data)
{
	struct sleepstate *ss = data;

	pm_wakeup_ws_event(ss->ws, 200, true);
	return IRQ_HANDLED;
}

static void sleepstate_unregister(void *data)
{
	struct sleepstate *ss = data;

	unregister_pm_notifier(&ss->nb);
	wakeup_source_unregister(ss->ws);
}

static int sleepstate_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct sleepstate *ss;
	unsigned int bit;
	int irq, ret;

	ss = devm_kzalloc(dev, sizeof(*ss), GFP_KERNEL);
	if (!ss)
		return -ENOMEM;

	ss->state = devm_qcom_smem_state_get(dev, NULL, &bit);
	if (IS_ERR(ss->state))
		return dev_err_probe(dev, PTR_ERR(ss->state), "no smem state\n");

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	ss->ws = wakeup_source_register(dev, "smp2p-sleepstate");
	if (!ss->ws)
		return -ENOMEM;

	ss->nb.notifier_call = sleepstate_pm_notifier;
	ss->nb.priority = INT_MAX;
	ret = register_pm_notifier(&ss->nb);
	if (ret) {
		wakeup_source_unregister(ss->ws);
		return ret;
	}

	ret = devm_add_action_or_reset(dev, sleepstate_unregister, ss);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, irq, NULL, sleepstate_irq,
					IRQF_ONESHOT | IRQF_TRIGGER_RISING,
					"smp2p-sleepstate", ss);
	if (ret)
		return ret;

	enable_irq_wake(irq);
	qcom_smem_state_update_bits(ss->state, AWAKE_BIT, AWAKE_BIT);

	return 0;
}

static const struct of_device_id sleepstate_of_match[] = {
	{ .compatible = "qcom,smp2p-sleepstate" },
	{ }
};
MODULE_DEVICE_TABLE(of, sleepstate_of_match);

static struct platform_driver sleepstate_driver = {
	.probe = sleepstate_probe,
	.driver = {
		.name = "qcom-smp2p-sleepstate",
		.of_match_table = sleepstate_of_match,
	},
};
module_platform_driver(sleepstate_driver);

MODULE_DESCRIPTION("Qualcomm SMP2P sleep state");
MODULE_LICENSE("GPL");
