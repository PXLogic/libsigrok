/*
 * CH32H417 USB 传输核实现。
 *
 * 全部使用本工程的魔改 libusb；用法对齐 pxlogic.c / usb_ctrl.c。
 * 不依赖 CH375DLL。
 */

#include <config.h>
#include "protocol.h"
#include "ch32_usb.h"

#include <stdio.h>
#include <string.h>
#include <libusb.h>

/* ------------------------------------------------------------------ */
/* 打开 / 关闭                                                        */
/* ------------------------------------------------------------------ */

SR_PRIV int ch32_usb_open(struct sr_dev_inst *sdi)
{
	struct dev_context *devc;
	struct sr_usb_dev_inst *usb;
	int ret;

	devc = sdi->priv;
	usb = sdi->conn;

	if (!devc->usb_dev) {
		sr_err("usb_dev is NULL, cannot open.");
		return SR_ERR;
	}

	if ((ret = libusb_open(devc->usb_dev, &usb->devhdl)) != 0) {
		sr_err("Failed to open device: %s", libusb_error_name(ret));
		return SR_ERR;
	}

	libusb_set_auto_detach_kernel_driver(usb->devhdl, 1);

	/* 关闭 WinUSB RAW_IO 默认策略（16B 命令 bulk 握手需要非对齐传输）。
	 * 必须在 claim 之前设置，避免 claim 后 TRUE→FALSE 切换不可靠。
	 * 仅 Windows/内部 libusb 子模块存在此 fork API。 */
#ifdef HAVE_LIBUSB_OS_HANDLE
	libusb_set_raw_io_default(usb->devhdl, 0);
#endif

	if ((ret = libusb_claim_interface(usb->devhdl, CH32_USB_INTERFACE)) < 0) {
		sr_err("Failed to claim interface: %s", libusb_error_name(ret));
		libusb_close(usb->devhdl);
		usb->devhdl = NULL;
		return SR_ERR;
	}

	/* 记录 USB 速度（用于采样率/位宽判定） */
	devc->is_usb2 = !ch32_usb_is_usb3(sdi);

	return SR_OK;
}

SR_PRIV int ch32_usb_close(struct sr_dev_inst *sdi)
{
	struct sr_usb_dev_inst *usb;

	usb = sdi->conn;
	if (usb && usb->devhdl) {
		libusb_release_interface(usb->devhdl, CH32_USB_INTERFACE);
		libusb_close(usb->devhdl);
		usb->devhdl = NULL;
	}

	return SR_OK;
}

/* ------------------------------------------------------------------ */
/* 命令通道（阻塞 bulk，EP1）                                          */
/* ------------------------------------------------------------------ */

SR_PRIV int ch32_usb_cmd_write(struct sr_dev_inst *sdi, uint8_t *buf, int len)
{
	struct sr_usb_dev_inst *usb = sdi->conn;
	int transferred = 0;
	int ret;

	if (!usb || !usb->devhdl)
		return SR_ERR;

	ret = libusb_bulk_transfer(usb->devhdl, CH32_EP_CMD_OUT,
			buf, len, &transferred, CH32_CMD_TIMEOUT_MS);
	if (ret != 0) {
		int clr;

		sr_err("cmd write failed: %s", libusb_error_name(ret));

		/* 命令 OUT 超时只有两种可能：端点 STALL（清 halt 即可恢复），
		 * 或设备端不再取数据。两种都先按“清 halt 再重试一次”处理：
		 * 前者能立刻恢复，后者重试也只会再失败一次，代价可控。 */
		clr = libusb_clear_halt(usb->devhdl, CH32_EP_CMD_OUT);
		if (clr != 0)
			sr_warn("clear_halt(OUT 0x%02x) failed: %s",
					CH32_EP_CMD_OUT, libusb_error_name(clr));

		transferred = 0;
		ret = libusb_bulk_transfer(usb->devhdl, CH32_EP_CMD_OUT,
				buf, len, &transferred, CH32_CMD_TIMEOUT_MS);
		if (ret != 0) {
			sr_dbg("cmd OUT retry failed: %s", libusb_error_name(ret));
			return SR_ERR;
		}
		sr_dbg("cmd OUT recovered after clear_halt");
	}
	return SR_OK;
}

SR_PRIV int ch32_usb_cmd_read(struct sr_dev_inst *sdi, uint8_t *buf, int len, int *got)
{
	struct sr_usb_dev_inst *usb = sdi->conn;
	int transferred = 0;
	int ret;

	if (!usb || !usb->devhdl)
		return SR_ERR;

	ret = libusb_bulk_transfer(usb->devhdl, CH32_EP_CMD_IN,
			buf, len, &transferred, CH32_CMD_TIMEOUT_MS);
	if (ret != 0) {
		sr_err("cmd read failed: %s", libusb_error_name(ret));
		libusb_clear_halt(usb->devhdl, CH32_EP_CMD_IN);
		return SR_ERR;
	}
	if (got)
		*got = transferred;
	return SR_OK;
}

SR_PRIV void ch32_usb_cmd_flush(struct sr_dev_inst *sdi)
{
	struct sr_usb_dev_inst *usb = sdi->conn;
	uint8_t buffer[PACKET_SIZE_IN];
	int transferred, ret, retry = 0;

	if (!usb || !usb->devhdl)
		return;

	/* 短超时循环读，丢弃设备端未取走的命令响应残留 */
	while (retry++ < 10) {
		transferred = 0;
		ret = libusb_bulk_transfer(usb->devhdl, CH32_EP_CMD_IN,
				buffer, sizeof(buffer), &transferred, 1);
		if (ret != 0 || transferred == 0)
			break;
		sr_warn("stale cmd data flushed (0x%02x)", buffer[0]);
	}
}

/* ------------------------------------------------------------------ */
/* 流式采集（异步 bulk，EP2/EP3）                                     */
/* ------------------------------------------------------------------ */

static void LIBUSB_CALL ch32_receive_transfer(struct libusb_transfer *xfer)
{
	struct sr_dev_inst *sdi = xfer->user_data;
	struct dev_context *devc;

	devc = sdi->priv;

	/* 停机后不再碰数据，只把 pending 减回去，让 ch32_usb_stream_destroy()
	 * 知道这个 transfer 的回调已经走完、可以安全释放。 */
	g_mutex_lock(&devc->mutex);
	if (!devc->stream.running) {
		g_mutex_unlock(&devc->mutex);
		g_atomic_int_dec_and_test(&devc->stream.pending);
		return;
	}
	g_mutex_unlock(&devc->mutex);

	/* 只把正常完成的 transfer 交给数据处理。取消 / 超时 / 出错都不算停机
	 * 信号：采集进行中某一个 transfer 超时是很平常的（设备暂时没数据），
	 * 拿它当“停止”会误停。设备真的停了由数据通道的传输错误来判定，
	 * 见 ch32_usb_stream_failed()。 */
	if (xfer->status == LIBUSB_TRANSFER_COMPLETED) {
		if (xfer->actual_length > 0)
			ch32h417_handle_stream_data(sdi, xfer->buffer,
					xfer->actual_length);
	} else {
		if (!ch32_usb_stream_failed(sdi, "stream transfer", xfer->status))
			return; /* 环已被销毁，pending 已减，别再 resubmit */
	}

	/* resubmit 必须和 stop 的“清 running + cancel”在同一把锁下串行化，
	 * 否则会出现 stop 已经 cancel 完、回调又把 transfer 提交回去的漏网
	 * 之鱼——那只 transfer 之后再没人 cancel，回调会在 devc 释放后才到。 */
	g_mutex_lock(&devc->mutex);
	if (devc->stream.running && !devc->acq_aborted) {
		if (libusb_submit_transfer(xfer) != 0)
			sr_err("resubmit transfer failed");
		g_mutex_unlock(&devc->mutex);
	} else {
		g_mutex_unlock(&devc->mutex);
		g_atomic_int_dec_and_test(&devc->stream.pending);
	}
}

SR_PRIV int ch32_usb_stream_start(struct sr_dev_inst *sdi, uint8_t ep)
{
	struct dev_context *devc = sdi->priv;
	struct sr_usb_dev_inst *usb = sdi->conn;
	unsigned int i;

	devc->stream.ep = ep;
	devc->stream.num = CH32_NUM_TRANSFERS;
	devc->stream.running = TRUE;
	g_atomic_int_set(&devc->stream.pending, 0);
	devc->stream.xfer = g_try_malloc0(sizeof(*devc->stream.xfer) *
			devc->stream.num);
	if (!devc->stream.xfer) {
		devc->stream.running = FALSE;
		return SR_ERR_MALLOC;
	}

	for (i = 0; i < devc->stream.num; i++) {
		uint8_t *buf;
		struct libusb_transfer *xfer;

		buf = g_try_malloc(CH32_TRANSFER_SIZE);
		if (!buf) {
			ch32_usb_stream_stop(sdi, TRUE);
			return SR_ERR_MALLOC;
		}
		xfer = libusb_alloc_transfer(0);
		if (!xfer) {
			g_free(buf);
			ch32_usb_stream_stop(sdi, TRUE);
			return SR_ERR_MALLOC;
		}
		libusb_fill_bulk_transfer(xfer, usb->devhdl, ep, buf,
				CH32_TRANSFER_SIZE, ch32_receive_transfer,
				sdi, CH32_STREAM_TIMEOUT_MS);
		/* 先把 xfer 挂进数组、pending 加一，再 submit：submit 成功后
		 * 回调可能立刻在事件线程触发，停机时它会把 pending 减回去。 */
		devc->stream.xfer[i] = xfer;
		g_atomic_int_inc(&devc->stream.pending);
		if (libusb_submit_transfer(xfer) != 0) {
			sr_err("submit transfer failed (ep=0x%02x)", ep);
			g_atomic_int_dec_and_test(&devc->stream.pending);
			devc->stream.xfer[i] = NULL;
			libusb_free_transfer(xfer);
			g_free(buf);
			ch32_usb_stream_stop(sdi, TRUE);
			return SR_ERR;
		}
	}
	return SR_OK;
}

SR_PRIV int ch32_usb_stream_stop(struct sr_dev_inst *sdi, gboolean pump_events)
{
	struct dev_context *devc = sdi->priv;
	unsigned int i;
	gint64 deadline;
	gint left;

	if (!devc->stream.xfer || devc->stream.num == 0)
		return SR_OK;

	/* 先断掉“回调再提交”的路（在锁内），再到锁外逐个 cancel。
	 * cancel 放在锁外是为了避免后端同步回调造成的自锁。 */
	g_mutex_lock(&devc->mutex);
	devc->stream.running = FALSE;
	devc->acq_aborted = TRUE;
	g_mutex_unlock(&devc->mutex);

	for (i = 0; i < devc->stream.num; i++) {
		if (devc->stream.xfer[i])
			libusb_cancel_transfer(devc->stream.xfer[i]);
	}

	/* libusb 明确规定：cancel 之后、回调返回之前释放 transfer 属于
	 * undefined behaviour。取消完成回调由事件线程（sr_hotplug / 会话
	 * USB 事件源）派发，这里等 pending 归零再释放。设备失联时最多等
	 * 1s；超时宁可泄漏也不能 free，否则回调会踩已释放内存（实测会触发
	 * darwin_async_io_callback 空指针 / libusb actual_length 断言 abort）。
	 *
	 * 注意：这段等待只能在结束收尾里用（acquisition_stop / 新采集开始）。
	 * 绝不能放进采集运行中的数据回调——那边会递归进事件循环，把会话
	 * 提前跑完。见 ch32h417_handle_stream_data()。 */
	deadline = g_get_monotonic_time() + 1000 * G_TIME_SPAN_MILLISECOND;
	while ((left = g_atomic_int_get(&devc->stream.pending)) > 0 &&
	       g_get_monotonic_time() < deadline) {
		struct timeval tv = { 0, 5 * 1000 };
		int done = 0;

		/* 有独立事件线程时这里是空转；没有时由本函数把回调泵出来。
		 * 关设备路径（dev_close）必须传 pump=FALSE：那里 sdi 马上就要被
		 * std_dev_clear() 释放，取消回调再拿 sdi->priv 就是 UAF。 */
		if (pump_events && devc->sr_ctx && devc->sr_ctx->libusb_ctx)
			libusb_handle_events_timeout_completed(
					devc->sr_ctx->libusb_ctx, &tv, &done);
		else
			g_usleep(1000);
	}

	if ((left = g_atomic_int_get(&devc->stream.pending)) > 0) {
		sr_warn("stream stop: %d transfer(s) not reaped, leaking to avoid UAF",
				left);
		g_free(devc->stream.xfer);
		devc->stream.xfer = NULL;
		devc->stream.num = 0;
		return SR_ERR;
	}

	for (i = 0; i < devc->stream.num; i++) {
		struct libusb_transfer *xfer = devc->stream.xfer[i];

		if (!xfer)
			continue;
		g_free(xfer->buffer);
		xfer->buffer = NULL;
		libusb_free_transfer(xfer);
		devc->stream.xfer[i] = NULL;
	}
	g_free(devc->stream.xfer);
	devc->stream.xfer = NULL;
	devc->stream.num = 0;

	return SR_OK;
}

SR_PRIV gboolean ch32_usb_stream_active(struct sr_dev_inst *sdi)
{
	struct dev_context *devc = sdi->priv;
	gboolean active;

	g_mutex_lock(&devc->mutex);
	active = devc->stream.running;
	g_mutex_unlock(&devc->mutex);

	return active;
}

/*
 * 数据通道报告了致命错误（设备被拔掉等）。返回 FALSE 表示环已经不在，
 * 回调不该再 resubmit。
 *
 * 数据端点出 NO_DEVICE 时设备已经不在了，命令通道必然也发不出去，
 * 此时保持流继续跑没有任何意义，反而会让设备侧持续推送。这里只置
 * acq_aborted，由会话侧（acquisition_check_cb）统一走停止路径：
 * 在这一层直接发停止命令会重入 libusb 事件处理 / 会话停止。
 *
 * 注意这里故意不处理 LIBUSB_TRANSFER_CANCELLED 之外的超时：采集中单个
 * transfer 超时是常态，不能当停机。
 */
SR_PRIV gboolean ch32_usb_stream_failed(struct sr_dev_inst *sdi,
		const char *what, int status)
{
	struct dev_context *devc = sdi->priv;
	gboolean running;

	/* 只有“设备没了”才算致命。采集中单个 transfer 超时（TIMED_OUT）
	 * 是正常现象——设备这一小段时间没有数据——绝不能当停机。 */
	if (status != LIBUSB_TRANSFER_NO_DEVICE)
		return TRUE;

	g_mutex_lock(&devc->mutex);
	running = devc->stream.running;
	if (running) {
		devc->acq_aborted = TRUE;
		sr_err("%s: device disconnected, aborting acquisition.", what);
	}
	g_mutex_unlock(&devc->mutex);

	return running;
}

/* ------------------------------------------------------------------ */
/* 事件泵（usb_source_add 回调）                                      */
/* ------------------------------------------------------------------ */

SR_PRIV int ch32_usb_event(int fd, int revents, void *cb_data)
{
	struct sr_dev_inst *sdi = cb_data;
	struct dev_context *devc = sdi->priv;
	struct timeval tv;
	int completed = 0;

	(void)fd;
	(void)revents;

	tv.tv_sec = 0;
	tv.tv_usec = 0;
	if (devc->sr_ctx)
		libusb_handle_events_timeout_completed(
				devc->sr_ctx->libusb_ctx, &tv, &completed);

	return TRUE;
}

/* ------------------------------------------------------------------ */
/* USB2 / USB3 判定                                                    */
/* ------------------------------------------------------------------ */

SR_PRIV int ch32_usb_is_usb3(struct sr_dev_inst *sdi)
{
	struct dev_context *devc = sdi->priv;
	enum libusb_speed sp;

	if (!devc->usb_dev)
		return FALSE;

	sp = libusb_get_device_speed(devc->usb_dev);
	return (sp == LIBUSB_SPEED_SUPER);
}

/* ------------------------------------------------------------------ */
/* 进入 IAP 模式（供固件升级界面调用，不依赖 sr_dev_inst）             */
/* ------------------------------------------------------------------ */

/* 最近一次 ch32_usb_enter_iap() 的失败原因（供固件升级界面显示给用户）。
 * 非线程安全：升级流程在单个工作线程里串行调用。 */
static char g_iap_err[256] = {0};

SR_PRIV const char *ch32_usb_iap_last_error(void)
{
	return g_iap_err[0] ? g_iap_err : "unknown";
}

SR_PRIV int ch32_usb_enter_iap(uint16_t vid, uint16_t pid)
{
	libusb_context *ctx = NULL;
	libusb_device **list = NULL;
	libusb_device_handle *hdl = NULL;
	uint8_t cmd[64] = {0};
	int num, i, transferred = 0;
	int ret = SR_ERR;
	int r = 0;
	gboolean saw = FALSE;   /* 是否见到过目标 VID/PID（区分"不存在"和"打不开"） */

	/* 命令包：Buf[0]=CMD_ENTER_IAP(0xAE)，其余清零（与原 CH375 版一致）。 */
	cmd[0] = 0xAE;
	g_iap_err[0] = '\0';

	if (libusb_init(&ctx) != 0) {
		snprintf(g_iap_err, sizeof(g_iap_err), "libusb_init failed");
		sr_err("IAP: libusb_init failed.");
		return SR_ERR;
	}

	num = libusb_get_device_list(ctx, &list);
	if (num < 0) {
		snprintf(g_iap_err, sizeof(g_iap_err),
				"enumerate USB devices failed");
		sr_err("IAP: failed to enumerate USB devices.");
		goto out;
	}

	for (i = 0; i < num; i++) {
		struct libusb_device_descriptor des;

		if (libusb_get_device_descriptor(list[i], &des) != 0)
			continue;
		if (des.idVendor != vid || des.idProduct != pid)
			continue;
		saw = TRUE;
		if (libusb_open(list[i], &hdl) != 0) {
			hdl = NULL;
			continue;
		}
		break;
	}

	if (!hdl) {
		if (saw)
			snprintf(g_iap_err, sizeof(g_iap_err),
					"%04x:%04x present but open failed", vid, pid);
		else
			snprintf(g_iap_err, sizeof(g_iap_err),
					"%04x:%04x not present", vid, pid);
		sr_err("IAP: device %04x:%04x not found.", vid, pid);
		goto out;
	}

	libusb_set_auto_detach_kernel_driver(hdl, 1);

	/* 与正常打开一致：claim 之前关闭 WinUSB RAW_IO 默认策略，
	 * 否则 64 字节命令包在 WinUSB 上会因对齐要求失败。 */
#ifdef HAVE_LIBUSB_OS_HANDLE
	libusb_set_raw_io_default(hdl, 0);
#endif

	r = libusb_claim_interface(hdl, CH32_USB_INTERFACE);
	if (r < 0) {
		/* 最常见的原因：设备已被本程序（或其它上位机）打开并占用。 */
		snprintf(g_iap_err, sizeof(g_iap_err),
				"claim interface %d failed (%s)", CH32_USB_INTERFACE,
				libusb_error_name(r));
		sr_err("IAP: failed to claim interface %d.", CH32_USB_INTERFACE);
		goto out;
	}

	/* 发送 0xAE；设备收到后进入 IAP 并重枚举，无需等待响应。 */
	r = libusb_bulk_transfer(hdl, CH32_EP_CMD_OUT, cmd, sizeof(cmd),
			&transferred, CH32_CMD_TIMEOUT_MS);
	if (r == 0) {
		sr_info("IAP: enter-IAP command sent (%d bytes).", transferred);
		ret = SR_OK;
	} else {
		snprintf(g_iap_err, sizeof(g_iap_err),
				"bulk transfer EP1 failed (%s)", libusb_error_name(r));
		sr_err("IAP: failed to send enter-IAP command.");
	}

	libusb_release_interface(hdl, CH32_USB_INTERFACE);

out:
	if (hdl)
		libusb_close(hdl);
	if (list)
		libusb_free_device_list(list, 1);
	if (ctx)
		libusb_exit(ctx);

	return ret;
}
