// SPDX-License-Identifier: GPL-2.0-only
/*
 * Si-In SIA8101 GPIO/OWI audio amplifier driver
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/spinlock.h>
#include <sound/soc.h>

#define SIA8101_MIN_OWI_MODE	1
#define SIA8101_MAX_OWI_MODE	16

struct sia8101_priv {
	struct device *dev;
	struct gpio_desc *enable_gpio;
	struct mutex lock;
	spinlock_t owi_lock;
	unsigned int owi_mode;
	bool enabled;
};

static void sia8101_enable(struct sia8101_priv *priv)
{
	unsigned long flags;
	unsigned int i;

	gpiod_set_value_cansleep(priv->enable_gpio, 0);
	usleep_range(1000, 1500);

	if (priv->owi_mode <= SIA8101_MIN_OWI_MODE ||
	    gpiod_cansleep(priv->enable_gpio)) {
		gpiod_set_value_cansleep(priv->enable_gpio, 1);
	} else {
		spin_lock_irqsave(&priv->owi_lock, flags);
		for (i = 0; i < priv->owi_mode - 1; i++) {
			gpiod_set_value(priv->enable_gpio, 1);
			udelay(2);
			gpiod_set_value(priv->enable_gpio, 0);
			udelay(2);
		}
		gpiod_set_value(priv->enable_gpio, 1);
		spin_unlock_irqrestore(&priv->owi_lock, flags);
	}

	usleep_range(2000, 3000);
	priv->enabled = true;
}

static void sia8101_disable(struct sia8101_priv *priv)
{
	gpiod_set_value_cansleep(priv->enable_gpio, 0);
	usleep_range(1000, 1500);
	priv->enabled = false;
}

static int sia8101_owi_mode_get(struct snd_kcontrol *kcontrol,
				struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *cmpnt = snd_kcontrol_chip(kcontrol);
	struct sia8101_priv *priv = snd_soc_component_get_drvdata(cmpnt);

	mutex_lock(&priv->lock);
	ucontrol->value.integer.value[0] = priv->owi_mode;
	mutex_unlock(&priv->lock);

	return 0;
}

static int sia8101_owi_mode_put(struct snd_kcontrol *kcontrol,
				struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *cmpnt = snd_kcontrol_chip(kcontrol);
	struct sia8101_priv *priv = snd_soc_component_get_drvdata(cmpnt);
	long val = ucontrol->value.integer.value[0];

	if (val < SIA8101_MIN_OWI_MODE || val > SIA8101_MAX_OWI_MODE)
		return -EINVAL;

	mutex_lock(&priv->lock);
	if (priv->owi_mode == (unsigned int)val) {
		mutex_unlock(&priv->lock);
		return 0;
	}
	priv->owi_mode = val;
	if (priv->enabled)
		sia8101_enable(priv);
	mutex_unlock(&priv->lock);

	return 1;
}

static int sia8101_pa_event(struct snd_soc_dapm_widget *w,
			    struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *cmpnt = snd_soc_dapm_to_component(w->dapm);
	struct sia8101_priv *priv = snd_soc_component_get_drvdata(cmpnt);

	mutex_lock(&priv->lock);
	switch (event) {
	case SND_SOC_DAPM_POST_PMU:
		sia8101_enable(priv);
		break;
	case SND_SOC_DAPM_PRE_PMD:
		sia8101_disable(priv);
		break;
	default:
		break;
	}
	mutex_unlock(&priv->lock);

	return 0;
}

static const struct snd_kcontrol_new sia8101_controls[] = {
	SOC_SINGLE_EXT("OWI Mode", SND_SOC_NOPM, 0, SIA8101_MAX_OWI_MODE, 0,
		       sia8101_owi_mode_get, sia8101_owi_mode_put),
};

static const struct snd_soc_dapm_widget sia8101_dapm_widgets[] = {
	SND_SOC_DAPM_INPUT("IN"),
	SND_SOC_DAPM_OUT_DRV_E("SPKR DRV", SND_SOC_NOPM, 0, 0, NULL, 0,
			       sia8101_pa_event,
			       SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_OUTPUT("SPKR"),
};

static const struct snd_soc_dapm_route sia8101_dapm_routes[] = {
	{ "SPKR DRV", NULL, "IN" },
	{ "SPKR", NULL, "SPKR DRV" },
};

static const struct snd_soc_component_driver sia8101_component_driver = {
	.controls = sia8101_controls,
	.num_controls = ARRAY_SIZE(sia8101_controls),
	.dapm_widgets = sia8101_dapm_widgets,
	.num_dapm_widgets = ARRAY_SIZE(sia8101_dapm_widgets),
	.dapm_routes = sia8101_dapm_routes,
	.num_dapm_routes = ARRAY_SIZE(sia8101_dapm_routes),
};

static int sia8101_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct sia8101_priv *priv;
	u32 mode = SIA8101_MIN_OWI_MODE;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = dev;
	mutex_init(&priv->lock);
	spin_lock_init(&priv->owi_lock);

	priv->enable_gpio = devm_gpiod_get(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(priv->enable_gpio))
		return dev_err_probe(dev, PTR_ERR(priv->enable_gpio),
				     "Failed to get enable GPIO\n");

	of_property_read_u32(dev->of_node, "si,owi-mode", &mode);
	priv->owi_mode = clamp_t(u32, mode, SIA8101_MIN_OWI_MODE,
				 SIA8101_MAX_OWI_MODE);

	platform_set_drvdata(pdev, priv);

	return devm_snd_soc_register_component(dev, &sia8101_component_driver,
					       NULL, 0);
}

static const struct of_device_id sia8101_of_match[] = {
	{ .compatible = "si,sia8101" },
	{ }
};
MODULE_DEVICE_TABLE(of, sia8101_of_match);

static struct platform_driver sia8101_driver = {
	.probe = sia8101_probe,
	.driver = {
		.name = "sia8101",
		.of_match_table = sia8101_of_match,
	},
};
module_platform_driver(sia8101_driver);

MODULE_DESCRIPTION("Si-In SIA8101 GPIO/OWI Audio Amplifier Driver");
MODULE_LICENSE("GPL");
