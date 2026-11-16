// SPDX-License-Identifier: GPL-2.0
/*
 * Host PCM over the AFE real-time proxy ports.
 *
 * The DSP plays a call's downlink into RT_PROXY_RX_1 and captures its uplink
 * from RT_PROXY_TX_1 when the voice mixers route there (q6voice-dai). This
 * driver gives the host the other side of those two ports as a sound card of
 * its own: a capture PCM that reads the downlink and a playback PCM that
 * writes the uplink, for example to bridge a call to a Bluetooth headset.
 *
 * A period timer sends one read or write command per period; the DSP's
 * acknowledgement advances the pointer, as the downstream msm-pcm-afe driver
 * does. The back ends that start the ports belong to the voice path, so data
 * only flows while it runs.
 */

#include <linux/dma-mapping.h>
#include <linux/hrtimer.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <sound/pcm.h>
#include <sound/soc.h>
#include <dt-bindings/sound/qcom,q6afe.h>
#include "q6afe.h"

#define DRV_NAME			"q6afe-rt-proxy"
#define AFE_PORT_DATA_CMD_RT_PROXY_PORT_WRITE_V2	0x000100ED
#define AFE_PORT_DATA_CMD_RT_PROXY_PORT_READ_V2		0x000100EE

#define RTP_PERIOD_BYTES_MIN	320
#define RTP_PERIOD_BYTES_MAX	7680
#define RTP_PERIODS_MIN		2
#define RTP_PERIODS_MAX		16
#define RTP_BUFFER_BYTES_MAX	(RTP_PERIOD_BYTES_MAX * RTP_PERIODS_MAX)

struct rtp_stream {
	struct snd_pcm_substream *substream;
	struct device *dev;
	struct hrtimer timer;
	ktime_t period_time;
	u64 dsp_addr;			/* buffer start as the DSP sees it */
	u32 handle;			/* the DSP's memory map handle */
	bool mapped, registered, running;
	unsigned int pos;		/* bytes acknowledged, within the buffer */
	unsigned int period_bytes, buffer_bytes;
	atomic_t in_flight;
	int port_index;
};

struct rtp_priv {
	struct device *dev;
	long long sid;
	struct rtp_stream stream[2];
	struct snd_soc_card card;
};

static const struct snd_pcm_hardware rtp_hardware = {
	.info = SNDRV_PCM_INFO_MMAP | SNDRV_PCM_INFO_MMAP_VALID |
		SNDRV_PCM_INFO_INTERLEAVED | SNDRV_PCM_INFO_BLOCK_TRANSFER,
	.formats = SNDRV_PCM_FMTBIT_S16_LE,
	.rates = SNDRV_PCM_RATE_48000,
	.rate_min = 48000,
	.rate_max = 48000,
	.channels_min = 1,
	.channels_max = 2,
	.buffer_bytes_max = RTP_BUFFER_BYTES_MAX,
	.period_bytes_min = RTP_PERIOD_BYTES_MIN,
	.period_bytes_max = RTP_PERIOD_BYTES_MAX,
	.periods_min = RTP_PERIODS_MIN,
	.periods_max = RTP_PERIODS_MAX,
};

/*
 * The card registration takes the device's driver data, so the private data is
 * reached through the card embedded in it.
 */
static struct rtp_priv *rtp_from_component(struct snd_soc_component *c)
{
	return container_of(c->card, struct rtp_priv, card);
}

static struct rtp_stream *rtp_get(struct snd_soc_component *c,
				  struct snd_pcm_substream *substream)
{
	return &rtp_from_component(c)->stream[substream->stream];
}

static void rtp_send(struct rtp_stream *s)
{
	int ret;

	if (atomic_read(&s->in_flight))
		return;		/* the DSP has not answered the last one yet */
	atomic_set(&s->in_flight, 1);
	ret = q6afe_rt_proxy_data(s->dev, s->port_index, s->dsp_addr + s->pos,
				  s->handle, s->period_bytes);
	if (ret) {
		atomic_set(&s->in_flight, 0);
		dev_err_ratelimited(s->dev, "rt proxy data command failed: %d\n", ret);
	}
}

static enum hrtimer_restart rtp_timer(struct hrtimer *t)
{
	struct rtp_stream *s = container_of(t, struct rtp_stream, timer);

	if (!READ_ONCE(s->running))
		return HRTIMER_NORESTART;
	rtp_send(s);
	hrtimer_forward_now(t, s->period_time);
	return HRTIMER_RESTART;
}

/* atomic context: acknowledgements and port events from the AFE service */
static void rtp_event(u32 opcode, u32 status, u16 event, void *priv)
{
	struct rtp_stream *s = priv;

	if (opcode != AFE_PORT_DATA_CMD_RT_PROXY_PORT_READ_V2 &&
	    opcode != AFE_PORT_DATA_CMD_RT_PROXY_PORT_WRITE_V2) {
		dev_dbg(s->dev, "port event %u\n", event);
		return;
	}

	atomic_set(&s->in_flight, 0);
	if (!READ_ONCE(s->running))
		return;
	if (status) {
		dev_dbg_ratelimited(s->dev, "rt proxy data status 0x%x\n", status);
		return;
	}
	s->pos += s->period_bytes;
	if (s->pos >= s->buffer_bytes)
		s->pos = 0;
	snd_pcm_period_elapsed(s->substream);
}

static int rtp_open(struct snd_soc_component *c,
		    struct snd_pcm_substream *substream)
{
	struct rtp_stream *s = rtp_get(c, substream);
	int ret;

	snd_soc_set_runtime_hwparams(substream, &rtp_hardware);
	ret = snd_pcm_hw_constraint_integer(substream->runtime,
					    SNDRV_PCM_HW_PARAM_PERIODS);
	if (ret < 0)
		return ret;

	s->substream = substream;
	s->port_index = substream->stream == SNDRV_PCM_STREAM_PLAYBACK ?
			RT_PROXY_TX_1 : RT_PROXY_RX_1;
	return 0;
}

static void rtp_release(struct rtp_stream *s)
{
	if (s->registered) {
		q6afe_rt_proxy_unregister(s->dev, s->port_index);
		s->registered = false;
	}
	if (s->mapped) {
		q6afe_memory_unmap(s->dev, s->handle);
		s->mapped = false;
	}
}

static int rtp_close(struct snd_soc_component *c,
		     struct snd_pcm_substream *substream)
{
	struct rtp_stream *s = rtp_get(c, substream);

	rtp_release(s);
	s->substream = NULL;
	return 0;
}

static int rtp_prepare(struct snd_soc_component *c,
		       struct snd_pcm_substream *substream)
{
	struct rtp_priv *rtp = rtp_from_component(c);
	struct snd_pcm_runtime *rt = substream->runtime;
	struct rtp_stream *s = rtp_get(c, substream);
	int ret;

	rtp_release(s);

	s->period_bytes = snd_pcm_lib_period_bytes(substream);
	s->buffer_bytes = snd_pcm_lib_buffer_bytes(substream);
	s->period_time = ns_to_ktime(div_u64((u64)NSEC_PER_SEC * rt->period_size,
					     rt->rate));
	s->pos = 0;
	atomic_set(&s->in_flight, 0);

	s->dsp_addr = rt->dma_addr;
	if (rtp->sid >= 0)
		s->dsp_addr |= (u64)rtp->sid << 32;

	ret = q6afe_memory_map(s->dev, s->dsp_addr, s->buffer_bytes, &s->handle);
	if (ret) {
		dev_err(s->dev, "AFE memory map of %u bytes at 0x%llx failed: %d\n",
			s->buffer_bytes, s->dsp_addr, ret);
		return ret;
	}
	s->mapped = true;

	ret = q6afe_rt_proxy_register(s->dev, s->port_index, rtp_event, s);
	if (ret) {
		dev_err(s->dev, "rt proxy port register failed: %d\n", ret);
		rtp_release(s);
		return ret;
	}
	s->registered = true;
	return 0;
}

static int rtp_trigger(struct snd_soc_component *c,
		       struct snd_pcm_substream *substream, int cmd)
{
	struct rtp_stream *s = rtp_get(c, substream);

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
		WRITE_ONCE(s->running, true);
		hrtimer_start(&s->timer, s->period_time, HRTIMER_MODE_REL);
		break;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
		WRITE_ONCE(s->running, false);
		hrtimer_try_to_cancel(&s->timer);
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static snd_pcm_uframes_t rtp_pointer(struct snd_soc_component *c,
				     struct snd_pcm_substream *substream)
{
	struct rtp_stream *s = rtp_get(c, substream);

	return bytes_to_frames(substream->runtime, s->pos);
}

static int rtp_pcm_new(struct snd_soc_component *c,
		       struct snd_soc_pcm_runtime *rtd)
{
	snd_pcm_set_managed_buffer_all(rtd->pcm, SNDRV_DMA_TYPE_DEV, c->dev,
				       RTP_BUFFER_BYTES_MAX, RTP_BUFFER_BYTES_MAX);
	return 0;
}

static const struct snd_soc_component_driver rtp_component = {
	.name		= DRV_NAME,
	.open		= rtp_open,
	.close		= rtp_close,
	.prepare	= rtp_prepare,
	.trigger	= rtp_trigger,
	.pointer	= rtp_pointer,
	.pcm_new	= rtp_pcm_new,
};

static struct snd_soc_dai_driver rtp_dais[] = {
	{
		.name = "rt-proxy-host-playback",
		.playback = {
			.stream_name = "RT Proxy Host Playback",
			.rates = SNDRV_PCM_RATE_48000,
			.formats = SNDRV_PCM_FMTBIT_S16_LE,
			.channels_min = 1,
			.channels_max = 2,
		},
	},
	{
		.name = "rt-proxy-host-capture",
		.capture = {
			.stream_name = "RT Proxy Host Capture",
			.rates = SNDRV_PCM_RATE_48000,
			.formats = SNDRV_PCM_FMTBIT_S16_LE,
			.channels_min = 1,
			.channels_max = 2,
		},
	},
};

SND_SOC_DAILINK_DEFS(rtp_playback,
	DAILINK_COMP_ARRAY(COMP_CPU("rt-proxy-host-playback")),
	DAILINK_COMP_ARRAY(COMP_DUMMY()),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(rtp_capture,
	DAILINK_COMP_ARRAY(COMP_CPU("rt-proxy-host-capture")),
	DAILINK_COMP_ARRAY(COMP_DUMMY()),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

static struct snd_soc_dai_link rtp_links[] = {
	{
		.name = "RT Proxy Uplink",
		.stream_name = "RT Proxy Uplink",
		.playback_only = 1,
		SND_SOC_DAILINK_REG(rtp_playback),
	},
	{
		.name = "RT Proxy Downlink",
		.stream_name = "RT Proxy Downlink",
		.capture_only = 1,
		SND_SOC_DAILINK_REG(rtp_capture),
	},
};

static int rtp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct of_phandle_args args;
	struct rtp_priv *rtp;
	int i, ret;

	rtp = devm_kzalloc(dev, sizeof(*rtp), GFP_KERNEL);
	if (!rtp)
		return -ENOMEM;
	rtp->dev = dev;

	ret = of_parse_phandle_with_fixed_args(dev->of_node, "iommus", 1, 0, &args);
	rtp->sid = ret < 0 ? -1 : args.args[0] & 0x0f;
	if (ret >= 0)
		of_node_put(args.np);

	/*
	 * The DSP address carries the SMMU stream id in bits 32 and up, so the
	 * buffer's own address must stay below 4 GiB (as for q6asm-dai).
	 */
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	for (i = 0; i < 2; i++) {
		rtp->stream[i].dev = dev;
		hrtimer_setup(&rtp->stream[i].timer, rtp_timer, CLOCK_MONOTONIC,
			      HRTIMER_MODE_REL);
	}
	ret = devm_snd_soc_register_component(dev, &rtp_component, rtp_dais,
					      ARRAY_SIZE(rtp_dais));
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(rtp_links); i++)
		rtp_links[i].platforms->of_node = dev->of_node;
	for (i = 0; i < ARRAY_SIZE(rtp_links); i++)
		rtp_links[i].cpus->of_node = dev->of_node;

	rtp->card.name = "RTProxy";
	rtp->card.owner = THIS_MODULE;
	rtp->card.dev = dev;
	rtp->card.dai_link = rtp_links;
	rtp->card.num_links = ARRAY_SIZE(rtp_links);

	return devm_snd_soc_register_card(dev, &rtp->card);
}

static void rtp_remove(struct platform_device *pdev)
{
	struct snd_soc_card *card = platform_get_drvdata(pdev);
	struct rtp_priv *rtp = container_of(card, struct rtp_priv, card);
	int i;

	for (i = 0; i < 2; i++)
		hrtimer_cancel(&rtp->stream[i].timer);
}

static const struct of_device_id rtp_of_match[] = {
	{ .compatible = "qcom,q6afe-rt-proxy" },
	{}
};
MODULE_DEVICE_TABLE(of, rtp_of_match);

static struct platform_driver rtp_driver = {
	.driver = {
		.name = DRV_NAME,
		.of_match_table = rtp_of_match,
	},
	.probe = rtp_probe,
	.remove = rtp_remove,
};
module_platform_driver(rtp_driver);

MODULE_DESCRIPTION("Host PCM over the Q6 AFE real-time proxy ports");
MODULE_LICENSE("GPL");
