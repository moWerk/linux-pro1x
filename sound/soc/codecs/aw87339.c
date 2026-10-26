// SPDX-License-Identifier: GPL-2.0-only
//
// aw87339.c -- Awinic AW87339 class-K speaker amplifier
//
// Minimal driver for devices (F(x)tec Pro1X) where the amplifier is fed by
// the headphone outputs of a codec.  The vendor kernel loads its register
// sequences from firmware blobs; they are tiny and identical for the
// "music" scene on both amplifiers, so they are hardcoded here.  The first
// register write powers the amplifier down, the last one enables it.
//
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/regmap.h>
#include <sound/soc.h>

#define AW87339_REG_SYSCTRL	0x01
#define AW87339_REG_MAX		0x64
#define AW87339_PWR_DOWN	0x00

struct aw87339 {
	struct regmap *regmap;
	struct gpio_desc *enable;
	struct mutex lock;
	bool powered;	/* the DAPM path through the amplifier is up */
	bool on;	/* the amplifier is enabled */
};

static const struct reg_sequence aw87339_music_seq[] = {
	{ 0x01, 0x06 },
	{ 0x02, 0xa3 },
	{ 0x03, 0x06 },
	{ 0x04, 0x05 },
	{ 0x05, 0x0c },	/* gain */
	{ 0x06, 0x07 },
	{ 0x07, 0x52 },
	{ 0x08, 0x03 },
	{ 0x09, 0x08 },
	{ 0x0a, 0x96 },
	{ 0x62, 0x01 },
	{ 0x63, 0x00 },
	{ 0x64, 0x00 },
	{ 0x01, 0x0e },	/* enable */
};

static const struct regmap_config aw87339_regmap = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = AW87339_REG_MAX,
};

static int aw87339_amp_on(struct device *dev, struct aw87339 *aw)
{
	int ret;

	if (aw->on)
		return 0;
	gpiod_set_value_cansleep(aw->enable, 1);
	usleep_range(2000, 3000);
	ret = regmap_multi_reg_write(aw->regmap, aw87339_music_seq,
				     ARRAY_SIZE(aw87339_music_seq));
	if (ret)
		dev_err(dev, "enable sequence failed: %d\n", ret);
	else
		aw->on = true;
	return ret;
}

static void aw87339_amp_off(struct aw87339 *aw)
{
	if (!aw->on)
		return;
	regmap_write(aw->regmap, AW87339_REG_SYSCTRL, AW87339_PWR_DOWN);
	usleep_range(10000, 12000);	/* let the output stage ramp down */
	gpiod_set_value_cansleep(aw->enable, 0);
	aw->on = false;
}

static int aw87339_event(struct snd_soc_dapm_widget *w,
			 struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component = snd_soc_dapm_to_component(w->dapm);
	struct aw87339 *aw = snd_soc_component_get_drvdata(component);
	int ret = 0;

	mutex_lock(&aw->lock);
	switch (event) {
	case SND_SOC_DAPM_POST_PMU:
		aw->powered = true;
		ret = aw87339_amp_on(component->dev, aw);
		break;
	case SND_SOC_DAPM_PRE_PMD:
		aw->powered = false;
		aw87339_amp_off(aw);
		break;
	}
	mutex_unlock(&aw->lock);

	return ret;
}

/*
 * As a codec on the playback link the amplifier gets the stream's mute before
 * the other codecs (it comes first in the link's codec list): at stream stop
 * it switches off before the RX macro mutes and the DSP port stops. DAPM only
 * powers it down 20-40 ms later; in that gap it amplified the stop as a loud
 * click on every PulseAudio idle suspend.
 */
static int aw87339_mute_stream(struct snd_soc_dai *dai, int mute, int stream)
{
	struct aw87339 *aw = snd_soc_component_get_drvdata(dai->component);
	int ret = 0;

	if (stream != SNDRV_PCM_STREAM_PLAYBACK)
		return 0;

	mutex_lock(&aw->lock);
	if (mute)
		aw87339_amp_off(aw);
	else if (aw->powered)
		ret = aw87339_amp_on(dai->dev, aw);
	mutex_unlock(&aw->lock);

	return ret;
}

static const struct snd_soc_dai_ops aw87339_dai_ops = {
	.mute_stream	= aw87339_mute_stream,
	.no_capture_mute = 1,
};

static struct snd_soc_dai_driver aw87339_dai = {
	.name = "aw87339",
	.playback = {
		.stream_name	= "Playback",
		.channels_min	= 1,
		.channels_max	= 2,
		.rates		= SNDRV_PCM_RATE_8000_192000,
		.formats	= SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S24_LE |
				  SNDRV_PCM_FMTBIT_S32_LE,
	},
	.ops = &aw87339_dai_ops,
};

static const struct snd_soc_dapm_widget aw87339_dapm_widgets[] = {
	SND_SOC_DAPM_INPUT("IN"),
	/*
	 * Anti-pop: as a speaker widget the amplifier is powered up last and down first.
	 * It switches on once the codec output has settled (POST_PMU) and off before the
	 * codec powers down (PRE_PMD), so it never amplifies the codec's power transients.
	 *
	 * The speaker widget is the output endpoint itself and carries the name "OUT":
	 * a pin switch on "OUT" ("Spk0 OUT Switch") then really takes the amplifier out
	 * of the path. Behind a separate OUTPUT widget it did not, because DAPM counts a
	 * SPK widget as an endpoint of its own, and the speakers kept playing on the
	 * headphone path, which feeds them.
	 */
	SND_SOC_DAPM_SPK("OUT", aw87339_event),
};

static const struct snd_soc_dapm_route aw87339_dapm_routes[] = {
	{ "OUT", NULL, "IN" },
};

static const struct snd_soc_component_driver aw87339_component = {
	.dapm_widgets		= aw87339_dapm_widgets,
	.num_dapm_widgets	= ARRAY_SIZE(aw87339_dapm_widgets),
	.dapm_routes		= aw87339_dapm_routes,
	.num_dapm_routes	= ARRAY_SIZE(aw87339_dapm_routes),
	.idle_bias_on		= 0,
	.use_pmdown_time	= 1,
	.endianness		= 1,
};

static int aw87339_i2c_probe(struct i2c_client *i2c)
{
	struct aw87339 *aw;

	aw = devm_kzalloc(&i2c->dev, sizeof(*aw), GFP_KERNEL);
	if (!aw)
		return -ENOMEM;

	mutex_init(&aw->lock);
	i2c_set_clientdata(i2c, aw);

	aw->regmap = devm_regmap_init_i2c(i2c, &aw87339_regmap);
	if (IS_ERR(aw->regmap))
		return dev_err_probe(&i2c->dev, PTR_ERR(aw->regmap),
				     "regmap init failed\n");

	/*
	 * Keep the amplifier off at probe: enabling it here only to read the chip ID made it
	 * switch on and off with no signal at every boot, an audible pop. The first DAPM
	 * power-up enables it and writes the configuration.
	 */
	aw->enable = devm_gpiod_get(&i2c->dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(aw->enable))
		return dev_err_probe(&i2c->dev, PTR_ERR(aw->enable),
				     "failed to get enable gpio\n");

	return devm_snd_soc_register_component(&i2c->dev, &aw87339_component,
					       &aw87339_dai, 1);
}

static const struct i2c_device_id aw87339_i2c_id[] = {
	{ "aw87339" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, aw87339_i2c_id);

static const struct of_device_id aw87339_of_match[] = {
	{ .compatible = "awinic,aw87339" },
	{ }
};
MODULE_DEVICE_TABLE(of, aw87339_of_match);

static struct i2c_driver aw87339_i2c_driver = {
	.driver = {
		.name = "aw87339",
		.of_match_table = aw87339_of_match,
	},
	.probe = aw87339_i2c_probe,
	.id_table = aw87339_i2c_id,
};
module_i2c_driver(aw87339_i2c_driver);

MODULE_DESCRIPTION("Awinic AW87339 speaker amplifier driver");
MODULE_LICENSE("GPL");
