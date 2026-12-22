// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple SMC (System Management Controller) MFD driver
 *
 * Copyright The Asahi Linux Contributors
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/iopoll.h>
#include <linux/suspend.h>
#include <linux/device.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/math.h>
#include <linux/mfd/core.h>
#include <linux/mfd/macsmc.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/overflow.h>
#include <linux/platform_device.h>
#include <linux/soc/apple/rtkit.h>
#include <linux/soc/apple/sleep.h>
#include <linux/delay.h>
#include <linux/unaligned.h>

#define SMC_ENDPOINT			0x20

/* We don't actually know the true size here but this seem reasonable */
#define SMC_SHMEM_SIZE			0x1000
#define SMC_MAX_SIZE			255

#define SMC_MSG_READ_KEY		0x10
#define SMC_MSG_WRITE_KEY		0x11
#define SMC_MSG_GET_KEY_BY_INDEX	0x12
#define SMC_MSG_GET_KEY_INFO		0x13
#define SMC_MSG_INITIALIZE		0x17
#define SMC_MSG_NOTIFICATION		0x18
#define SMC_MSG_RW_KEY			0x20

#define SMC_DATA			GENMASK_ULL(63, 32)
#define SMC_WSIZE			GENMASK_ULL(31, 24)
#define SMC_SIZE			GENMASK_ULL(23, 16)
#define SMC_ID				GENMASK_ULL(15, 12)
#define SMC_MSG				GENMASK_ULL(7, 0)
#define SMC_RESULT			SMC_MSG

#define SMC_TIMEOUT_MS		500

static const struct mfd_cell apple_smc_devs[] = {
	MFD_CELL_NAME("macsmc-input"),
	MFD_CELL_NAME("macsmc-power"),
	MFD_CELL_OF("macsmc-gpio", NULL, NULL, 0, 0, "apple,smc-gpio"),
	MFD_CELL_OF("macsmc-low-gpio", NULL, NULL, 0, 0, "apple,smc-low-gpio"),
	MFD_CELL_OF("macsmc-hwmon", NULL, NULL, 0, 0, "apple,smc-hwmon"),
	MFD_CELL_OF("macsmc-reboot", NULL, NULL, 0, 0, "apple,smc-reboot"),
	MFD_CELL_OF("macsmc-rtc", NULL, NULL, 0, 0, "apple,smc-rtc"),
};

/*
 * WKTP, the wake type (aurora ae550867, Diljit Singh): a wake from firmware deep
 * sleep on a non-HID source leaves the SMC in Silent Running (Power Nap) until
 * the OS writes WKTP = 0 for a full wake: fan at 0 RPM, budgets clamped. Probed
 * from the key's info (j416s has it: macOS writes it in its sleep round), written
 * once at probe and after every resume that isn't a dark wake.
 */
#define SMC_WAKE_TYPE_FULL	0U

static void apple_smc_write_full_wake(struct apple_smc *smc)
{
	int ret = apple_smc_write_u8(smc, SMC_KEY(WKTP), SMC_WAKE_TYPE_FULL);

	if (ret < 0)
		dev_warn(smc->dev, "Failed to write WKTP = %u: %d\n", SMC_WAKE_TYPE_FULL, ret);
}

static void apple_smc_probe_wktp(struct apple_smc *smc)
{
	struct apple_smc_key_info info;
	int ret;

	ret = apple_smc_get_key_info(smc, SMC_KEY(WKTP), &info);
	if (ret < 0 || info.size != sizeof(u8) || !(info.flags & APPLE_SMC_WRITABLE))
		return;

	smc->has_wktp = true;
	apple_smc_write_full_wake(smc);
}

static bool apple_smc_reply_arrived(struct apple_smc *smc)
{
	apple_rtkit_poll(smc->rtk);

	return completion_done(&smc->cmd_done);
}

static int apple_smc_cmd_locked(struct apple_smc *smc, u64 cmd, u64 arg,
				  u64 size, u64 wsize, u32 *ret_data)
{
	u8 result;
	int ret;
	u64 msg;

	lockdep_assert_held(&smc->mutex);

	if (smc->boot_stage != APPLE_SMC_INITIALIZED)
		return -EIO;
	if (smc->atomic_mode)
		return -EIO;
	/* Told the AP is idle: it answers nothing until told it's on again */
	if (smc->ap_notified)
		return -EAGAIN;

	reinit_completion(&smc->cmd_done);

	smc->msg_id = (smc->msg_id + 1) & 0xf;
	msg = (FIELD_PREP(SMC_MSG, cmd) |
	       FIELD_PREP(SMC_SIZE, size) |
	       FIELD_PREP(SMC_WSIZE, wsize) |
	       FIELD_PREP(SMC_ID, smc->msg_id) |
	       FIELD_PREP(SMC_DATA, arg));

	ret = apple_rtkit_send_message(smc->rtk, SMC_ENDPOINT, msg, NULL, false);
	if (ret) {
		dev_err(smc->dev, "Failed to send command\n");
		return ret;
	}

	if (smc->polled) {
		/* The noirq phase: no interrupt completes it, poll the mailbox (native5) */
		bool done;

		ret = read_poll_timeout(apple_smc_reply_arrived, done, done, 100,
					SMC_TIMEOUT_MS * USEC_PER_MSEC, false, smc);
	} else {
		ret = wait_for_completion_timeout(&smc->cmd_done,
						  msecs_to_jiffies(SMC_TIMEOUT_MS)) > 0 ?
		      0 : -ETIMEDOUT;
	}
	if (ret) {
		dev_err(smc->dev, "Command timed out (%llx)", msg);
		return -ETIMEDOUT;
	}

	if (FIELD_GET(SMC_ID, smc->cmd_ret) != smc->msg_id) {
		dev_err(smc->dev, "Command sequence mismatch (expected %d, got %d)\n",
			smc->msg_id, (unsigned int)FIELD_GET(SMC_ID, smc->cmd_ret));
		return -EIO;
	}

	result = FIELD_GET(SMC_RESULT, smc->cmd_ret);
	if (result)
		return -EIO;

	if (ret_data)
		*ret_data = FIELD_GET(SMC_DATA, smc->cmd_ret);

	return FIELD_GET(SMC_SIZE, smc->cmd_ret);
}

static int apple_smc_cmd(struct apple_smc *smc, u64 cmd, u64 arg,
			 u64 size, u64 wsize, u32 *ret_data)
{
	guard(mutex)(&smc->mutex);

	return apple_smc_cmd_locked(smc, cmd, arg, size, wsize, ret_data);
}

static int apple_smc_rw_locked(struct apple_smc *smc, smc_key key,
				const void *wbuf, size_t wsize,
				void *rbuf, size_t rsize)
{
	u64 smc_size, smc_wsize;
	u32 rdata;
	int ret;
	u64 cmd;

	lockdep_assert_held(&smc->mutex);

	if (rsize > SMC_MAX_SIZE)
		return -EINVAL;
	if (wsize > SMC_MAX_SIZE)
		return -EINVAL;

	if (rsize && wsize) {
		cmd = SMC_MSG_RW_KEY;
		memcpy_toio(smc->shmem.iomem, wbuf, wsize);
		smc_size = rsize;
		smc_wsize = wsize;
	} else if (wsize && !rsize) {
		cmd = SMC_MSG_WRITE_KEY;
		memcpy_toio(smc->shmem.iomem, wbuf, wsize);
		/*
		 * Setting size to the length we want to write and wsize to 0
		 * looks silly but that's how the SMC protocol works ¯\_(ツ)_/¯
		 */
		smc_size = wsize;
		smc_wsize = 0;
	} else if (!wsize && rsize) {
		cmd = SMC_MSG_READ_KEY;
		smc_size = rsize;
		smc_wsize = 0;
	} else {
		return -EINVAL;
	}

	ret = apple_smc_cmd_locked(smc, cmd, key, smc_size, smc_wsize, &rdata);
	if (ret < 0)
		return ret;

	if (rsize) {
		/*
		 * Small data <= 4 bytes is returned as part of the reply
		 * message which is sent over the mailbox FIFO. Everything
		 * bigger has to be copied from SRAM which is mapped as
		 * Device memory.
		 */
		if (rsize <= 4)
			memcpy(rbuf, &rdata, rsize);
		else
			memcpy_fromio(rbuf, smc->shmem.iomem, rsize);
	}

	return ret;
}

int apple_smc_read(struct apple_smc *smc, smc_key key, void *buf, size_t size)
{
	guard(mutex)(&smc->mutex);

	return apple_smc_rw_locked(smc, key, NULL, 0, buf, size);
}
EXPORT_SYMBOL(apple_smc_read);

int apple_smc_write(struct apple_smc *smc, smc_key key, const void *buf, size_t size)
{
	guard(mutex)(&smc->mutex);

	return apple_smc_rw_locked(smc, key, buf, size, NULL, 0);
}
EXPORT_SYMBOL(apple_smc_write);

int apple_smc_rw(struct apple_smc *smc, smc_key key, const void *wbuf, size_t wsize,
		 void *rbuf, size_t rsize)
{
	guard(mutex)(&smc->mutex);

	return apple_smc_rw_locked(smc, key, wbuf, wsize, rbuf, rsize);
}
EXPORT_SYMBOL(apple_smc_rw);

int apple_smc_get_key_by_index(struct apple_smc *smc, int index, smc_key *key)
{
	int ret;

	ret = apple_smc_cmd(smc, SMC_MSG_GET_KEY_BY_INDEX, index, 0, 0, key);

	*key = swab32(*key);
	return ret;
}
EXPORT_SYMBOL(apple_smc_get_key_by_index);

int apple_smc_get_key_info(struct apple_smc *smc, smc_key key, struct apple_smc_key_info *info)
{
	u8 key_info[6];
	int ret;

	ret = apple_smc_cmd(smc, SMC_MSG_GET_KEY_INFO, key, 0, 0, NULL);
	if (ret >= 0 && info) {
		memcpy_fromio(key_info, smc->shmem.iomem, sizeof(key_info));
		info->size = key_info[0];
		info->type_code = get_unaligned_be32(&key_info[1]);
		info->flags = key_info[5];
	}
	return ret;
}
EXPORT_SYMBOL(apple_smc_get_key_info);

int apple_smc_enter_atomic(struct apple_smc *smc)
{
	guard(mutex)(&smc->mutex);

	/*
	 * Disable notifications since this is called before shutdown and no
	 * notification handler will be able to handle the notification
	 * using atomic operations only. Also ignore any failure here
	 * because we're about to shut down or reboot anyway.
	 * We can't use apple_smc_write_flag here since that would try to lock
	 * smc->mutex again.
	 */
	const u8 flag = 0;

	apple_smc_rw_locked(smc, SMC_KEY(NTAP), &flag, sizeof(flag), NULL, 0);

	smc->atomic_mode = true;

	return 0;
}
EXPORT_SYMBOL(apple_smc_enter_atomic);

int apple_smc_write_atomic(struct apple_smc *smc, smc_key key, const void *buf, size_t size)
{
	guard(spinlock_irqsave)(&smc->lock);
	u8 result;
	int ret;
	u64 msg;

	if (size > SMC_MAX_SIZE || size == 0)
		return -EINVAL;

	if (smc->boot_stage != APPLE_SMC_INITIALIZED)
		return -EIO;
	if (!smc->atomic_mode)
		return -EIO;

	memcpy_toio(smc->shmem.iomem, buf, size);
	smc->msg_id = (smc->msg_id + 1) & 0xf;
	msg = (FIELD_PREP(SMC_MSG, SMC_MSG_WRITE_KEY) |
	       FIELD_PREP(SMC_SIZE, size) |
	       FIELD_PREP(SMC_ID, smc->msg_id) |
	       FIELD_PREP(SMC_DATA, key));
	smc->atomic_pending = true;

	ret = apple_rtkit_send_message(smc->rtk, SMC_ENDPOINT, msg, NULL, true);
	if (ret < 0) {
		dev_err(smc->dev, "Failed to send command (%d)\n", ret);
		return ret;
	}

	while (smc->atomic_pending) {
		ret = apple_rtkit_poll(smc->rtk);
		if (ret < 0) {
			dev_err(smc->dev, "RTKit poll failed (%llx)", msg);
			return ret;
		}
		udelay(100);
	}

	if (FIELD_GET(SMC_ID, smc->cmd_ret) != smc->msg_id) {
		dev_err(smc->dev, "Command sequence mismatch (expected %d, got %d)\n",
			smc->msg_id, (unsigned int)FIELD_GET(SMC_ID, smc->cmd_ret));
		return -EIO;
	}

	result = FIELD_GET(SMC_RESULT, smc->cmd_ret);
	if (result)
		return -EIO;

	return FIELD_GET(SMC_SIZE, smc->cmd_ret);
}
EXPORT_SYMBOL(apple_smc_write_atomic);

static void apple_smc_rtkit_crashed(void *cookie, const void *bfr, size_t bfr_len)
{
	struct apple_smc *smc = cookie;

	smc->boot_stage = APPLE_SMC_ERROR_CRASHED;
	dev_err(smc->dev, "SMC crashed! Your system will reboot in a few seconds...\n");
}

static int apple_smc_rtkit_shmem_setup(void *cookie, struct apple_rtkit_shmem *bfr)
{
	struct apple_smc *smc = cookie;
	size_t bfr_end;

	if (!bfr->iova) {
		dev_err(smc->dev, "RTKit wants a RAM buffer\n");
		return -EIO;
	}

	if (check_add_overflow(bfr->iova, bfr->size - 1, &bfr_end))
		return -EFAULT;

	if (bfr->iova < smc->sram->start || bfr->iova > smc->sram->end ||
	    bfr_end > smc->sram->end) {
		dev_err(smc->dev, "RTKit buffer request outside SRAM region: [0x%llx, 0x%llx]\n",
			(unsigned long long)bfr->iova,
			(unsigned long long)bfr_end);
		return -EFAULT;
	}

	bfr->iomem = smc->sram_base + (bfr->iova - smc->sram->start);
	bfr->is_mapped = true;

	return 0;
}

static bool apple_smc_rtkit_recv_early(void *cookie, u8 endpoint, u64 message)
{
	struct apple_smc *smc = cookie;

	if (endpoint != SMC_ENDPOINT) {
		dev_warn(smc->dev, "Received message for unknown endpoint 0x%x\n", endpoint);
		return false;
	}

	if (smc->boot_stage == APPLE_SMC_BOOTING) {
		int ret;

		smc->shmem.iova = message;
		smc->shmem.size = SMC_SHMEM_SIZE;
		ret = apple_smc_rtkit_shmem_setup(smc, &smc->shmem);
		if (ret < 0) {
			smc->boot_stage = APPLE_SMC_ERROR_NO_SHMEM;
			dev_err(smc->dev, "Failed to initialize shared memory (%d)\n", ret);
		} else {
			smc->boot_stage = APPLE_SMC_INITIALIZED;
		}
		complete(&smc->init_done);
	} else if (FIELD_GET(SMC_MSG, message) == SMC_MSG_NOTIFICATION) {
		/* Handle these in the RTKit worker thread */
		return false;
	} else {
		smc->cmd_ret = message;
		if (smc->atomic_pending)
			smc->atomic_pending = false;
		else
			complete(&smc->cmd_done);
	}

	return true;
}

static void apple_smc_rtkit_recv(void *cookie, u8 endpoint, u64 message)
{
	struct apple_smc *smc = cookie;

	if (endpoint != SMC_ENDPOINT) {
		dev_warn(smc->dev, "Received message for unknown endpoint 0x%x\n", endpoint);
		return;
	}

	if (FIELD_GET(SMC_MSG, message) != SMC_MSG_NOTIFICATION) {
		dev_warn(smc->dev, "Received unknown message from worker: 0x%llx\n", message);
		return;
	}

	blocking_notifier_call_chain(&smc->event_handlers, FIELD_GET(SMC_DATA, message), NULL);
}

static const struct apple_rtkit_ops apple_smc_rtkit_ops = {
	.crashed = apple_smc_rtkit_crashed,
	.recv_message = apple_smc_rtkit_recv,
	.recv_message_early = apple_smc_rtkit_recv_early,
	.shmem_setup = apple_smc_rtkit_shmem_setup,
};

static void apple_smc_rtkit_shutdown(void *data)
{
	struct apple_smc *smc = data;

	/* Shut down SMC firmware, if it's not completely wedged */
	if (apple_rtkit_is_running(smc->rtk))
		apple_rtkit_quiesce(smc->rtk);
}

static void apple_smc_disable_notifications(void *data)
{
	struct apple_smc *smc = data;

	apple_smc_write_flag(smc, SMC_KEY(NTAP), false);
}

static int apple_smc_pm_notify(struct notifier_block *nb, unsigned long action, void *data);
static void apple_smc_pm_unregister(void *data);

/*
 * An SMC told MBSE = slpa and AP IDLE, then reset with no wake (a deadline reset during a sleep's
 * entry), answers the boot chain but not the next owner's INIT: the wake gets no acknowledgement at all
 * (IOP 0x0, AP 0x0). AP ON brings it back; quiesced again, it takes the wake (tanabota notes/sleep/30).
 * Never after a wake that got any acknowledgement: AP ON on an SMC whose AP is already ON crashes it.
 */
static bool unstick;
module_param(unstick, bool, 0444);
MODULE_PARM_DESC(unstick, "Bring back an SMC left asleep by a reset during a sleep (AP ON, quiesce, wake)");

static int apple_smc_wake(struct apple_smc *smc)
{
	int ret;

	ret = apple_rtkit_wake(smc->rtk);
	if (ret != -ETIME || !unstick)
		return ret;

	ret = apple_rtkit_unstick(smc->rtk);
	if (ret == -EBUSY)
		return -ETIME;	/* it answered part of the wake: not this state */
	if (ret) {
		dev_err(smc->dev, "Failed to bring back the SMC: %d\n", ret);
		return ret;
	}
	dev_warn(smc->dev, "SMC answered nothing; brought back with AP ON and a quiesce\n");
	ret = apple_rtkit_wake(smc->rtk);
	if (!ret)
		dev_info(smc->dev, "SMC woke after AP ON and a quiesce\n");
	return ret;
}

static int apple_smc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct apple_smc *smc;
	__be32 count;
	int ret;

	smc = devm_kzalloc(dev, sizeof(*smc), GFP_KERNEL);
	if (!smc)
		return -ENOMEM;

	mutex_init(&smc->mutex);
	smc->dev = &pdev->dev;
	smc->sram_base = devm_platform_get_and_ioremap_resource(pdev, 1, &smc->sram);
	if (IS_ERR(smc->sram_base))
		return dev_err_probe(dev, PTR_ERR(smc->sram_base), "Failed to map SRAM region");

	smc->rtk = devm_apple_rtkit_init(dev, smc, NULL, 0, &apple_smc_rtkit_ops);
	if (IS_ERR(smc->rtk))
		return dev_err_probe(dev, PTR_ERR(smc->rtk), "Failed to initialize RTKit");

	smc->boot_stage = APPLE_SMC_BOOTING;
	ret = apple_smc_wake(smc);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to wake up SMC");

	ret = devm_add_action_or_reset(dev, apple_smc_rtkit_shutdown, smc);
	if (ret)
		return ret;

	ret = apple_rtkit_start_ep(smc->rtk, SMC_ENDPOINT);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to start SMC endpoint");

	init_completion(&smc->init_done);
	init_completion(&smc->cmd_done);

	ret = apple_rtkit_send_message(smc->rtk, SMC_ENDPOINT,
				       FIELD_PREP(SMC_MSG, SMC_MSG_INITIALIZE), NULL, false);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to send init message");

	if (wait_for_completion_timeout(&smc->init_done, msecs_to_jiffies(SMC_TIMEOUT_MS)) == 0) {
		dev_err(dev, "Timed out initializing SMC");
		return -ETIMEDOUT;
	}

	if (smc->boot_stage != APPLE_SMC_INITIALIZED) {
		dev_err(dev, "SMC failed to boot successfully, boot stage=%d\n", smc->boot_stage);
		return -EIO;
	}

	dev_set_drvdata(&pdev->dev, smc);
	BLOCKING_INIT_NOTIFIER_HEAD(&smc->event_handlers);

	ret = apple_smc_read(smc, SMC_KEY(#KEY), &count, sizeof(count));
	if (ret >= 0 && ret != sizeof(count))
		ret = -EINVAL;
	if (ret < 0)
		return dev_err_probe(smc->dev, ret, "Failed to get key count");
	smc->key_count = be32_to_cpu(count);

	apple_smc_probe_wktp(smc);

	smc->pm_nb.notifier_call = apple_smc_pm_notify;
	ret = register_pm_notifier(&smc->pm_nb);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, apple_smc_pm_unregister, smc);
	if (ret)
		return ret;

	/* Enable notifications */
	apple_smc_write_flag(smc, SMC_KEY(NTAP), true);
	ret = devm_add_action_or_reset(dev, apple_smc_disable_notifications, smc);
	if (ret)
		return ret;

	ret = devm_mfd_add_devices(smc->dev, PLATFORM_DEVID_NONE,
				   apple_smc_devs, ARRAY_SIZE(apple_smc_devs),
				   NULL, 0, NULL);
	if (ret)
		return dev_err_probe(smc->dev, ret, "Failed to register sub-devices");


	return 0;
}

static const struct of_device_id apple_smc_of_match[] = {
	{ .compatible = "apple,t8103-smc" },
	{ .compatible = "apple,smc" },
	{},
};
MODULE_DEVICE_TABLE(of, apple_smc_of_match);

/*
 * apple-sleep's sequencer (native5; aurora's SMC sleep path by function): the
 * sleep warning (MBSE = slpw) at its .begin, the commit (MBSE = slpa, then the
 * AP idle notice) after the devices' noirq suspend, and at the wake the AP on
 * notice and MBSE = waka.
 */
#define SMC_SLEEP_IDLE_MS	1

static void apple_smc_set_polled(struct apple_smc *smc, bool polled)
{
	guard(mutex)(&smc->mutex);

	smc->polled = polled;
}

static void apple_smc_set_ap_notified(struct apple_smc *smc, bool notified)
{
	guard(mutex)(&smc->mutex);

	smc->ap_notified = notified;
}

static int apple_smc_ap_power(struct apple_smc *smc, bool on)
{
	return smc->polled ? apple_rtkit_ap_power_noirq(smc->rtk, on) :
			     apple_rtkit_ap_power(smc->rtk, on);
}

static int apple_smc_notice_idle(struct apple_smc *smc)
{
	int ret;

	/*
	 * Commands fail from here on. The mutex isn't held across the notice: the
	 * answer comes through the same path as the notifications, and those can
	 * be waiting for this mutex.
	 */
	apple_smc_set_ap_notified(smc, true);
	ret = apple_smc_ap_power(smc, false);
	if (ret) {
		/* Taken and not answered, perhaps, so undo it. */
		apple_smc_ap_power(smc, true);
		apple_smc_set_ap_notified(smc, false);
		dev_err(smc->dev, "SMC did not take the sleep notice: %d\n", ret);
	}
	return ret;
}

static void apple_smc_write_mbse(struct apple_smc *smc, smc_key value)
{
	int ret = apple_smc_write_u32(smc, SMC_KEY(MBSE), value);

	if (ret)
		dev_err(smc->dev, "Failed to issue MBSE = %p4ch: %d\n", &value, ret);
}

int apple_smc_sleep_seq_warn(struct apple_smc *smc)
{
	int ret;

	smc->sleep_seq = true;
	ret = apple_smc_write_u32(smc, SMC_KEY(MBSE), SMC_KEY(slpw));
	if (ret)
		dev_err(smc->dev, "Failed to issue MBSE = slpw: %d\n", ret);
	else
		smc->sleep_warned = true;

	return ret;
}
EXPORT_SYMBOL_GPL(apple_smc_sleep_seq_warn);

/* After the devices' noirq suspend: their interrupts are off, so the replies are polled for. */
int apple_smc_sleep_seq_commit(struct apple_smc *smc, unsigned int arm_us, unsigned int idle_us,
			       bool skip_slpa)
{
	int ret = 0;

	apple_smc_set_polled(smc, true);
	if (skip_slpa)
		dev_info(smc->dev, "bench: MBSE = slpa skipped, the AP idle notice only\n");
	else
		ret = apple_smc_write_u32(smc, SMC_KEY(MBSE), SMC_KEY(slpa));
	smc->seq_slpa_ret = ret;
	smc->seq_notice_ret = -EINVAL;
	if (ret) {
		dev_err(smc->dev, "Failed to issue MBSE = slpa: %d\n", ret);
	} else {
		apple_sleep_bench_probe(smc, "after slpa", false);
		udelay(arm_us);
		ret = apple_smc_notice_idle(smc);
		smc->seq_notice_ret = ret;
		if (!ret)
			udelay(idle_us);
	}
	apple_smc_set_polled(smc, false);

	return ret;
}
EXPORT_SYMBOL_GPL(apple_smc_sleep_seq_commit);

/* Bench: what the last commit's slpa and AP idle notice returned */
void apple_smc_sleep_seq_rets(struct apple_smc *smc, int *slpa, int *notice)
{
	*slpa = smc->seq_slpa_ret;
	*notice = smc->seq_notice_ret;
}
EXPORT_SYMBOL_GPL(apple_smc_sleep_seq_rets);

static void apple_smc_bench_key_name(char *out, smc_key key)
{
	int i;

	for (i = 0; i < 4; i++) {
		char c = (char)(key >> (24 - 8 * i));

		out[i] = (c >= 0x20 && c < 0x7f && c != ' ' && c != '=') ? c : '?';
	}
	out[4] = 0;
}

/* Bench: read-only; "KEY=hex" for each of @keys appended to @buf (reads in polled mode if @polled) */
int apple_smc_bench_read_line(struct apple_smc *smc, const smc_key *keys, int n, char *buf, size_t size,
			      bool polled)
{
	int i, len = 0;

	if (polled)
		apple_smc_set_polled(smc, true);
	for (i = 0; i < n; i++) {
		struct apple_smc_key_info info = {};
		u8 val[32];
		char nm[5];
		int ret = apple_smc_get_key_info(smc, keys[i], &info);

		if (!ret && (!info.size || info.size > sizeof(val)))
			ret = -E2BIG;
		if (!ret)
			ret = apple_smc_read(smc, keys[i], val, info.size);
		apple_smc_bench_key_name(nm, keys[i]);
		if (ret < 0)
			len += scnprintf(buf + len, size - len, " %s=err%d", nm, ret);
		else
			len += scnprintf(buf + len, size - len, " %s=%*phN", nm, info.size, val);
	}
	if (polled)
		apple_smc_set_polled(smc, false);
	return len;
}
EXPORT_SYMBOL_GPL(apple_smc_bench_read_line);

void apple_smc_bench_edge_keys(struct apple_smc *smc, const char *tag, bool polled)
{
	static const smc_key keys[] = { SMC_KEY(WKTP), SMC_KEY(MBSE), SMC_KEY(MBSW), SMC_KEY(MSLD) };
	char line[160];
	int len;

	len = scnprintf(line, sizeof(line), "bench: smc edge keys (%s%s):", tag, polled ? ", polled" : "");
	apple_smc_bench_read_line(smc, keys, ARRAY_SIZE(keys), line + len, sizeof(line) - len, polled);
	dev_info(smc->dev, "%s\n", line);
}
EXPORT_SYMBOL_GPL(apple_smc_bench_edge_keys);

/* apple_sleep.smc_notify's wake bits (native5): 32 IOP_PWR_STATE 0x9 (not carried), 64 WKTP <- 0, 128 gp03 */
#define SMC_WAKE_WKTP0		BIT(6)
#define SMC_WAKE_GP03		BIT(7)

static void apple_smc_sleep_wake(struct apple_smc *smc)
{
	unsigned int bits = apple_sleep_bench_smc_wake_bits();
	u32 event = 0, pmvc;
	u8 record[8] = {};
	int ret;

	ret = apple_smc_ap_power(smc, true);
	if (ret)
		dev_err(smc->dev, "SMC did not take the wake notice: %d\n", ret);
	apple_smc_set_ap_notified(smc, false);
	if (!apple_smc_read_u32(smc, SMC_KEY(MBSE), &event) &&
	    apple_smc_read(smc, SMC_KEY(MBSW), record, sizeof(record)) >= 0)
		dev_info(smc->dev, "wake record: MBSE %#x, MBSW %8ph\n", event, record);

	apple_smc_write_mbse(smc, SMC_KEY(waka));
	smc->sleep_warned = false;
	if (bits & SMC_WAKE_WKTP0) {
		u8 zero = 0;

		ret = apple_smc_write(smc, SMC_KEY(WKTP), &zero, sizeof(zero));
		if (!ret)
			ret = apple_smc_write(smc, SMC_KEY(WKTP), &zero, sizeof(zero));
		dev_info(smc->dev, "bench: WKTP <- 0 twice at wake: %d\n", ret);
	}
	/* Bench: macOS toggles vdd_cio at the wake too (apple_sleep.smc_notify bit 3) */
	if (apple_sleep_bench_pmvc_wake(&pmvc)) {
		ret = apple_smc_write_u32(smc, SMC_KEY(pmVC), pmvc);
		dev_info(smc->dev, "pmVC <- %#x at wake: %d\n", pmvc, ret);
	}
	apple_sleep_bench_probe(smc, "after the SMC wake", false);
	if (bits & SMC_WAKE_GP03) {
		int r1, r2;

		r1 = apple_smc_write_u32(smc, SMC_KEY(gp03), 0x00800000);
		mdelay(10);
		r2 = apple_smc_write_u32(smc, SMC_KEY(gp03), 0x00800001);
		dev_info(smc->dev, "bench: gp03 <- 0x00800000, 10 ms, <- 0x00800001 at wake: %d, %d\n", r1, r2);
	}
}

/* A sleep refused after the warning: tell it the AP stays awake, and pmVC back if .begin wrote it */
static void apple_smc_sleep_refused(struct apple_smc *smc)
{
	u32 pmvc;
	int ret;

	apple_smc_write_mbse(smc, SMC_KEY(waka));
	smc->sleep_warned = false;
	if (apple_sleep_pmvc_refused(&pmvc)) {
		ret = apple_smc_write_u32(smc, SMC_KEY(pmVC), pmvc);
		dev_info(smc->dev, "pmVC <- %#x after a refused sleep: %d\n", pmvc, ret);
	}
}

static void apple_smc_complete(struct device *dev)
{
	struct apple_smc *smc = dev_get_drvdata(dev);

	smc->sleep_seq = false;
	if (smc->sleep_warned)
		apple_smc_sleep_refused(smc);
	if (smc->has_wktp && !pm_dark_wake())
		apple_smc_write_full_wake(smc);
}

/*
 * A device listed before the SMC refusing its .prepare: the PM core calls no .complete for
 * the SMC, so the refusal's rollback is done here (aurora's PM_POST_SUSPEND fallback, by function).
 */
static int apple_smc_pm_notify(struct notifier_block *nb, unsigned long action, void *data)
{
	struct apple_smc *smc = container_of(nb, struct apple_smc, pm_nb);

	if (action != PM_POST_SUSPEND || !smc->sleep_warned)
		return NOTIFY_DONE;
	dev_info(smc->dev, "a sleep refused before the SMC's .prepare: rolling back the warning\n");
	smc->sleep_seq = false;
	apple_smc_sleep_refused(smc);
	if (smc->has_wktp)
		apple_smc_write_full_wake(smc);
	return NOTIFY_DONE;
}

static void apple_smc_pm_unregister(void *data)
{
	struct apple_smc *smc = data;

	unregister_pm_notifier(&smc->pm_nb);
}

static int apple_smc_resume_noirq(struct device *dev)
{
	struct apple_smc *smc = dev_get_drvdata(dev);

	if (smc->ap_notified) {
		apple_smc_set_polled(smc, true);
		apple_smc_sleep_wake(smc);
		apple_smc_set_polled(smc, false);
	}
	return 0;
}

static const struct dev_pm_ops apple_smc_pm_ops = {
	.complete = pm_sleep_ptr(apple_smc_complete),
	NOIRQ_SYSTEM_SLEEP_PM_OPS(NULL, apple_smc_resume_noirq)
};

static struct platform_driver apple_smc_driver = {
	.driver = {
		.name = "macsmc",
		.of_match_table = apple_smc_of_match,
		.pm = pm_sleep_ptr(&apple_smc_pm_ops),
	},
	.probe = apple_smc_probe,
};
module_platform_driver(apple_smc_driver);

MODULE_AUTHOR("Hector Martin <marcan@marcan.st>");
MODULE_AUTHOR("Sven Peter <sven@kernel.org>");
MODULE_LICENSE("Dual MIT/GPL");
MODULE_DESCRIPTION("Apple SMC driver");
