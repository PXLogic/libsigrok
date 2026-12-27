/*
 * This file is part of the LogicAnalyzer project.
 * LogicAnaylzer is based on libsigrok.
 *
 * Copyright (C) 2026 Q2H2
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include <config.h>
#include "protocol.h"
#include <math.h>

/* 逻辑分析仪采样率 - USB 3.0 (最高200MHz) */
static const uint64_t logic_samplerates_usb3[] = {
	SR_MHZ(200),	
	SR_MHZ(187.5),	
	SR_MHZ(175),	
	SR_MHZ(162.5),	
	SR_MHZ(156.25), 
	SR_MHZ(150),	
	SR_MHZ(137.5),	
	SR_MHZ(125),	
	SR_MHZ(112.5),	
	SR_MHZ(100),	
	SR_MHZ(93.75),	
	SR_MHZ(87.5),	
	SR_MHZ(81.5),	
	SR_MHZ(75.125), 
	SR_MHZ(75),		
	SR_MHZ(68.75),	
	SR_MHZ(50),
	SR_MHZ(40),
	SR_MHZ(30),
	SR_MHZ(20),
	SR_MHZ(16),
	SR_MHZ(12),
	SR_MHZ(8),
	SR_MHZ(6),
	SR_MHZ(4),
};

/* 逻辑分析仪USB 2.0 16通道 (最高20MHz) */
static const uint64_t logic_samplerates_usb2_16ch[] = {
	SR_MHZ(20),
	SR_MHZ(16),
	SR_MHZ(12),
	SR_MHZ(8),
	SR_MHZ(6),
	SR_MHZ(4),
};

/* 逻辑分析仪USB 2.0 8通道 (最高40MHz) */
static const uint64_t logic_samplerates_usb2_8ch[] = {
	SR_MHZ(40),
	SR_MHZ(30),
	SR_MHZ(20),
	SR_MHZ(16),
	SR_MHZ(12),
	SR_MHZ(8),
	SR_MHZ(6),
	SR_MHZ(4),
};

/* ADC采样率 最高20MHz */
static const uint64_t adc_samplerates[] = {
	SR_MHZ(20),	  
	SR_MHZ(16),	  
	SR_MHZ(13.33),
	SR_MHZ(11.43),
	SR_MHZ(10),
};

static uint8_t resp_buffer[PACKET_SIZE_IN];
static int resp_len = 0;

/*
 * 命令通道的“写 + 等响应”必须整体互斥，见 dev_context::cmd_mutex。
 *
 * 只有一个命令在途时，设备响应必然属于它；否则（例如数据回调在会话
 * 运行线程里发停止命令、等待响应期间会话被收尾、应用随即在同一线程
 * 发起下一次采集）两边会互相吃掉对方的响应，表现为后续命令超时、
 * “第二次采集起不来”。这里用递归锁，允许已持有锁的调用链嵌套。
 */
SR_PRIV int ch32h417_send_command(struct sr_dev_inst *sdi,
							   uint8_t cmd, uint8_t len, const uint8_t *data)
{
	struct dev_context *devc = sdi ? sdi->priv : NULL;
	uint8_t out_buffer[PACKET_SIZE_OUT] = {0};
	int ret;

	if (len > (PACKET_SIZE_OUT - 2))
	{
		sr_err("Command data too long: %d > %d", len, PACKET_SIZE_OUT - 2);
		return SR_ERR_ARG;
	}

	out_buffer[0] = cmd;
	out_buffer[1] = len;
	if (len > 0 && data)
		memcpy(&out_buffer[2], data, len);

	if (devc)
		g_rec_mutex_lock(&devc->cmd_mutex);
	ret = ch32_usb_cmd_write(sdi, out_buffer, PACKET_SIZE_OUT);
	if (devc)
		g_rec_mutex_unlock(&devc->cmd_mutex);

	if (ret != SR_OK)
	{
		sr_err("Command 0x%02x send failed.", cmd);
		return SR_ERR;
	}

	sr_dbg("Sent command 0x%02x, len=%d", cmd, len);

	return SR_OK;
}

SR_PRIV int ch32h417_receive_response(struct sr_dev_inst *sdi,
								   uint8_t expected_cmd, uint8_t *data, int *len)
{
	struct dev_context *devc = sdi ? sdi->priv : NULL;
	int got = 0;
	int ret;

	if (devc)
		g_rec_mutex_lock(&devc->cmd_mutex);
	ret = ch32_usb_cmd_read(sdi, resp_buffer, PACKET_SIZE_IN, &got);
	if (devc)
		g_rec_mutex_unlock(&devc->cmd_mutex);

	if (ret != SR_OK)
	{
		sr_err("Command response read failed.");
		return SR_ERR;
	}

	resp_len = got;

	if (resp_len < 2)
	{
		sr_err("Response too short: %d bytes", resp_len);
		return SR_ERR;
	}

	if (resp_buffer[0] != expected_cmd)
	{
		sr_err("Unexpected response: 0x%02x (expected 0x%02x)",
			   resp_buffer[0], expected_cmd);
		return SR_ERR;
	}

	uint8_t resp_data_len = resp_buffer[1];
	if (resp_data_len > 0 && resp_buffer[2] != 0x00)
	{
		sr_err("Command failed with status 0x%02x", resp_buffer[2]);
		return SR_ERR;
	}

	if (len)
		*len = resp_data_len;
	if (data && resp_data_len > 1)
		memcpy(data, &resp_buffer[3], resp_data_len - 1);

	sr_dbg("Received response 0x%02x, len=%d", resp_buffer[0], resp_data_len);

	return SR_OK;
}


SR_PRIV int ch32h417_set_logic_params(const struct sr_dev_inst *sdi)
{
	struct dev_context *devc;
	uint8_t params[2];
	int ret;

	devc = sdi->priv;

	/* 采样位宽 */
	params[0] = devc->sample_width;

	/* 分频系数 */
	int div = 0;
	while (div < devc->num_samplerates &&
		   devc->samplerates[div] != devc->cur_samplerate)
	{
		div++;
	}
	if (div >= devc->num_samplerates)
	{
		sr_err("Invalid samplerate: %" PRIu64, devc->cur_samplerate);
		return SR_ERR_ARG;
	}
	params[1] = (uint8_t)div;

	sr_info("Setting logic params: width=0x%02x, div=%d", params[0], params[1]);

	ret = ch32h417_send_command((struct sr_dev_inst *)sdi, CMD_SET_LOGIC_PARAMS, 2, params);
	if (ret != SR_OK)
		return ret;

	return ch32h417_receive_response((struct sr_dev_inst *)sdi, RESP_SET_LOGIC_PARAMS, NULL, NULL);
}

/*
 * 设置DAC阈值
 * 发送两字节DAC值：buf[0] = 高位, buf[1] = 低位
 * 值范围：0-1024，0对应约3.3V，1024对应约1.2V
 */
SR_PRIV int ch32h417_set_threshold_value(const struct sr_dev_inst *sdi, uint16_t value)
{
	uint8_t params[2];
	int ret;

	params[0] = (value >> 8) & 0xFF;  /* 高位 */
	params[1] = value & 0xFF;          /* 低位 */

	sr_info("Setting DAC threshold: 0x%04x (%d)", value, value);

	ret = ch32h417_send_command((struct sr_dev_inst *)sdi, CMD_SET_LOGIC_LEVEL, 2, params);
	if (ret != SR_OK)
		return ret;

	return ch32h417_receive_response((struct sr_dev_inst *)sdi, RESP_SET_LOGIC_LEVEL, NULL, NULL);
}

/*
 * 获取逻辑分析仪参数
 */
SR_PRIV int ch32h417_get_logic_params(const struct sr_dev_inst *sdi,
								   uint8_t *width, uint8_t *div)
{
	uint8_t data[2];
	int len;
	int ret;
	gint64 t1, t2;

	t1 = g_get_monotonic_time();
	ret = ch32h417_send_command((struct sr_dev_inst *)sdi, CMD_GET_LOGIC_PARAMS, 0, NULL);
	t2 = g_get_monotonic_time();
	sr_dbg("ch32h417_get_logic_params: send_command took %" G_GINT64_FORMAT " us", t2 - t1);
	if (ret != SR_OK)
		return ret;

	t1 = g_get_monotonic_time();
	ret = ch32h417_receive_response((struct sr_dev_inst *)sdi, RESP_GET_LOGIC_PARAMS, data, &len);
	t2 = g_get_monotonic_time();
	sr_dbg("ch32h417_get_logic_params: receive_response took %" G_GINT64_FORMAT " us", t2 - t1);
	if (ret != SR_OK)
		return ret;

	if (width)
		*width = data[0];
	if (div)
		*div = data[1];

	sr_dbg("Got logic params: width=0x%02x, div=%d", data[0], data[1]);

	return SR_OK;
}

/*
 * 获取逻辑分析仪电压电平
 */
SR_PRIV int ch32h417_get_logic_level(const struct sr_dev_inst *sdi,
								  uint8_t *level)
{
	uint8_t data;
	int len;
	int ret;

	ret = ch32h417_send_command((struct sr_dev_inst *)sdi, CMD_GET_LOGIC_LEVEL, 0, NULL);
	if (ret != SR_OK)
		return ret;

	ret = ch32h417_receive_response((struct sr_dev_inst *)sdi, RESP_GET_LOGIC_LEVEL, &data, &len);
	if (ret != SR_OK)
		return ret;

	if (level)
		*level = data;

	sr_dbg("Got logic level: %d", data);

	return SR_OK;
}

/*
 * 设置ADC参数
 * Buf[0]: 0x8=8位ADC, 0x0a=10位ADC
 * Buf[1]: 分频系数 (0=20M, 1=10M, ..., 最多64分频)
 */
SR_PRIV int ch32h417_set_adc_params(const struct sr_dev_inst *sdi)
{
	struct dev_context *devc;
	uint8_t params[2];
	int ret;

	devc = sdi->priv;

	params[0] = devc->adc_width;

	/* 计算分频系数 */
	int div = 0;
	while (div < ARRAY_SIZE(adc_samplerates) &&
		   adc_samplerates[div] != devc->cur_samplerate)
	{
		div++;
	}
	if (div >= ARRAY_SIZE(adc_samplerates))
	{
		sr_err("Invalid ADC samplerate: %" PRIu64, devc->cur_samplerate);
		return SR_ERR_ARG;
	}
	div += 3;
	params[1] = (uint8_t)div;

	sr_info("Setting ADC params: width=0x%02x, div=%d", params[0], params[1]);

	ret = ch32h417_send_command((struct sr_dev_inst *)sdi, CMD_SET_ADC_PARAMS, 2, params);
	if (ret != SR_OK)
		return ret;

	return ch32h417_receive_response((struct sr_dev_inst *)sdi, RESP_SET_ADC_PARAMS, NULL, NULL);
}

/*
 * 设置ADC通道
 * Buf[0]: 0=通道1, 1=通道2
 */
SR_PRIV int ch32h417_set_adc_channel(const struct sr_dev_inst *sdi)
{
	struct dev_context *devc;
	uint8_t param;
	int ret;

	devc = sdi->priv;

	param = (uint8_t)devc->adc_channel;

	sr_info("Setting ADC channel: %d", param);

	ret = ch32h417_send_command((struct sr_dev_inst *)sdi, CMD_SET_ADC_CHANNEL, 1, &param);
	if (ret != SR_OK)
		return ret;

	return ch32h417_receive_response((struct sr_dev_inst *)sdi, RESP_SET_ADC_CHANNEL, NULL, NULL);
}

/*
 * 获取ADC参数
 */
SR_PRIV int ch32h417_get_adc_params(const struct sr_dev_inst *sdi,
								 uint8_t *width, uint8_t *div)
{
	uint8_t data[2];
	int len;
	int ret;

	ret = ch32h417_send_command((struct sr_dev_inst *)sdi, CMD_GET_ADC_PARAMS, 0, NULL);
	if (ret != SR_OK)
		return ret;

	ret = ch32h417_receive_response((struct sr_dev_inst *)sdi, RESP_GET_ADC_PARAMS, data, &len);
	if (ret != SR_OK)
		return ret;

	if (width)
		*width = data[0];
	if (div)
		*div = data[1];

	return SR_OK;
}

/*
 * 获取ADC通道
 */
SR_PRIV int ch32h417_get_adc_channel(const struct sr_dev_inst *sdi,
								  uint8_t *channel)
{
	uint8_t data;
	int len;
	int ret;

	ret = ch32h417_send_command((struct sr_dev_inst *)sdi, CMD_GET_ADC_CHANNEL, 0, NULL);
	if (ret != SR_OK)
		return ret;

	ret = ch32h417_receive_response((struct sr_dev_inst *)sdi, RESP_GET_ADC_CHANNEL, &data, &len);
	if (ret != SR_OK)
		return ret;

	if (channel)
		*channel = data;

	return SR_OK;
}

/*
 * 开始逻辑分析仪采集
 */
SR_PRIV int ch32h417_start_logic(const struct sr_dev_inst *sdi)
{
	sr_info("Starting logic acquisition");
	return ch32h417_send_command((struct sr_dev_inst *)sdi, CMD_START_LOGIC, 0, NULL);
}

/*
 * 停止逻辑分析仪采集
 */
SR_PRIV int ch32h417_stop_logic(const struct sr_dev_inst *sdi)
{
	sr_info("Stopping logic acquisition");
	return ch32h417_send_command((struct sr_dev_inst *)sdi, CMD_STOP_LOGIC, 0, NULL);
}

/*
 * 开始ADC采集
 */
SR_PRIV int ch32h417_start_adc(const struct sr_dev_inst *sdi)
{
	sr_info("Starting ADC acquisition");
	return ch32h417_send_command((struct sr_dev_inst *)sdi, CMD_START_ADC, 0, NULL);
}

/*
 * 停止ADC采集
 */
SR_PRIV int ch32h417_stop_adc(const struct sr_dev_inst *sdi)
{
	sr_info("Stopping ADC acquisition");
	return ch32h417_send_command((struct sr_dev_inst *)sdi, CMD_STOP_ADC, 0, NULL);
}

/*
 * 进入IAP模式（固件升级模式）
 * 命令: 0xAE + len(0)
 * 设备收到此命令后会进入IAP模式，可用于固件升级
 */
SR_PRIV int ch32h417_enter_iap(const struct sr_dev_inst *sdi)
{
	sr_info("Entering IAP mode for firmware upgrade");
	return ch32h417_send_command((struct sr_dev_inst *)sdi, CMD_ENTER_IAP, 0, NULL);
}

/* 发送停止命令并发送SR_DF_END */
static void send_stop_command(const struct sr_dev_inst *sdi)
{
	int ret = -1;
	struct dev_context *devc = sdi->priv;

	/* 停止命令在结束采集时可能和“重新开始采集”撞车（应用在会话停止
	 * 回调里立刻发下一轮 sr_session_start）；谁先拿到命令通道谁发完
	 * 再放锁，中间不插队。 */
	g_rec_mutex_lock(&devc->cmd_mutex);

	/* 发送停止命令 */
	if (devc->mode == MODE_LOGIC_ANALYZER)
	{
		ret = ch32h417_stop_logic(sdi);
		if (ret != SR_OK)
		{
			sr_warn("Failed to send stop logic command on finish.");
		}
	}
	else
	{
		ret = ch32h417_stop_adc(sdi);
		if (ret != SR_OK)
		{
			sr_warn("Failed to send stop ADC command on finish.");
		}
	}

	g_rec_mutex_unlock(&devc->cmd_mutex);
	
	/* 注：原 CH375 的"清除缓冲上传缓存"在 libusb 路径下由
	 * ch32_usb_stream_stop() 统一处理（在 finish_acquisition 中调用），
	 * 此处不再单独清理。 */
}

/*
 * 创建设备上下文
 */
SR_PRIV struct dev_context *ch32h417_dev_new(void)
{
	struct dev_context *devc;

	devc = g_malloc0(sizeof(struct dev_context));
	devc->mode = MODE_LOGIC_ANALYZER;
	devc->cur_samplerate = logic_samplerates_usb3[0];
	devc->limit_samples = 0;
	devc->limit_frames = 1;
	devc->capture_ratio = 0;
	devc->sample_width = SAMPLE_WIDTH_16BIT;
	devc->num_channels = 16; /* 默认16通道 */
	devc->voltage_level = VOLTAGE_3_3V;
	devc->adc_width = ADC_WIDTH_8BIT;
	devc->adc_channel = ADC_CHANNEL_1;
	devc->fw_version = 0;
	devc->is_usb2 = FALSE;
	devc->samplerates = logic_samplerates_usb3;
	devc->num_samplerates = ARRAY_SIZE(logic_samplerates_usb3);

	/* libusb 相关初始化（取代原 CH375 index/handle 模型） */
	devc->usb_dev = NULL;
	devc->sr_ctx = NULL;
	devc->stream.ep = 0;
	devc->stream.num = 0;
	devc->stream.xfer = NULL;
	devc->stream.running = FALSE;
	devc->buffer_size = BUFFER_UPLOAD_SIZE;

	g_mutex_init(&devc->mutex);

	g_rec_mutex_init(&devc->cmd_mutex);

	return devc;
}

/*
 * 检测USB速度（通过设备描述符中的bcdUSB字段）
 * USB设备描述符结构：
 *   偏移0: bLength (描述符长度)
 *   偏移1: bDescriptorType (描述符类型)
 *   偏移2-3: bcdUSB (USB版本，BCD编码)
 *   ...
 * 返回: TRUE表示USB 2.0，FALSE表示USB 3.0
 */
SR_PRIV gboolean ch32h417_detect_usb_speed(const struct sr_dev_inst *sdi)
{
	/* 用 libusb 枚举到的链路速度判定。注意固件里 USB2/USB3 的 PID 相同
	 * (0x5537)，不能靠 PID 区分，必须用 libusb_get_device_speed()。 */
	if (ch32_usb_is_usb3((struct sr_dev_inst *)sdi)) {
		sr_info("USB 3.0 device detected.");
		return FALSE;
	}
	sr_info("USB 2.0 device detected.");
	return TRUE;
}

/*
 * 获取固件版本号
 * CH32H417无FPGA，只有固件版本
 * 命令: 0xAC + len(0)
 * 返回: 0xBC + len(2) + Status(0x00) + buf[0](固件版本) + buf[1](硬件版本)
 */
SR_PRIV int ch32h417_get_fw_version(const struct sr_dev_inst *sdi)
{
	struct dev_context *devc;
	uint8_t data[2] = {0};
	int len;
	int ret;

	devc = sdi->priv;

	ret = ch32h417_send_command((struct sr_dev_inst *)sdi, CMD_GET_VERSION, 0, NULL);
	if (ret != SR_OK) {
		sr_err("Failed to send get version command");
		return ret;
	}

	ret = ch32h417_receive_response((struct sr_dev_inst *)sdi, RESP_GET_VERSION, data, &len);
	if (ret != SR_OK) {
		sr_err("Failed to receive version response");
		return ret;
	}

	if (len >= 2) {
		devc->fw_version = (data[0] << 8) | data[1];
		sr_info("Firmware version: %d, Hardware version: %d", data[0], data[1]);
	} else {
		sr_warn("Version response too short: %d", len);
		devc->fw_version = 0;
	}

	sr_dbg("Firmware version: 0x%04x", devc->fw_version);

	return SR_OK;
}

static int acquisition_check_cb(int fd, int revents, void *cb_data)
{
	struct sr_dev_inst *sdi = cb_data;
	struct dev_context *devc = sdi->priv;

	(void)fd;
	(void)revents;

	g_mutex_lock(&devc->mutex);
	gboolean should_stop = devc->acq_aborted;
	g_mutex_unlock(&devc->mutex);

	if (should_stop) {
		sr_dbg("acquisition_check_cb: thread requested stop");
		sr_dev_acquisition_stop(sdi);

		/* 收尾做完之后再显式摘掉本定时器源。
		 *
		 * 不能用 return G_SOURCE_REMOVE：G_SOURCE_REMOVE 与 FALSE 同值，
		 * fd_source_dispatch() 会把它当 keep=FALSE 处理，源被隐式销毁，
		 * finalize → sr_session_source_destroyed 在“事件源已经摘空”时
		 * 又装一次 stop_check_later()，一次停止就冒出两条收尾路径。
		 * 走 sr_session_source_remove() 才是标准的「从登记表摘掉」，
		 * 顺序确定、只触发一次。 */
		sr_session_source_remove(sdi->session, -1);
		return G_SOURCE_CONTINUE;
	}

	return G_SOURCE_CONTINUE;
}

static gpointer stop_command_thread_func(gpointer data)
{
	struct sr_dev_inst *sdi = data;
	send_stop_command(sdi);
	return NULL;
}

/* 发送逻辑分析仪数据 */
static void la_send_data_proc(struct sr_dev_inst *sdi,
			  uint8_t *data, size_t length, size_t unitsize)
{
	const struct sr_datafeed_logic logic = {
		.length = length,
		.unitsize = unitsize,
		.data = data};

	const struct sr_datafeed_packet packet = {
		.type = SR_DF_LOGIC,
		.payload = &logic};

	sr_session_send(sdi, &packet);
}

/* 发送ADC数据 */
static void adc_send_data_proc(struct sr_dev_inst *sdi,
							   uint8_t *data, size_t length, size_t sample_width)
{
	struct dev_context *devc;
	struct sr_datafeed_analog analog;
	struct sr_analog_encoding encoding;
	struct sr_analog_meaning meaning;
	struct sr_analog_spec spec;
	float *float_data;
	size_t num_samples;
	size_t i;
	uint16_t raw_sample;
	float voltage;

	devc = sdi->priv;

	/* 计算样本数量：8位ADC每样本1字节，10位ADC每样本2字节 */
	size_t sample_bytes = (devc->adc_width == ADC_WIDTH_10BIT) ? 2 : 1;
	num_samples = length / sample_bytes;

	/* 将原始ADC数据转换为float电压值 */
	float_data = g_try_malloc(sizeof(float) * num_samples);
	if (!float_data) {
		sr_err("Failed to allocate float buffer for ADC data");
		return;
	}

	for (i = 0; i < num_samples; i++) {
		/* 根据ADC位宽读取数据 */
		if (devc->adc_width == ADC_WIDTH_10BIT) {
			/* 10bit ADC：读取16位值 */
			raw_sample = *((uint16_t*)(data + i * 2));
			voltage = (float)(raw_sample & 0x3FF) * 320.0f / 220.0f / 1024.0 * 3.3;
		} else {
			/* 8bit ADC：读取8位值 */
			voltage = (float)data[i] * 320.0f / 220.0f / 256.0 * 3.3;
		}

		float_data[i] = voltage;
	}

	sr_analog_init(&analog, &encoding, &meaning, &spec, 2);
	analog.meaning->channels = devc->enabled_analog_channels;
	analog.meaning->mq = SR_MQ_VOLTAGE;
	analog.meaning->unit = SR_UNIT_VOLT;
	analog.meaning->mqflags = 0;
	analog.num_samples = num_samples;
	analog.data = float_data;

	const struct sr_datafeed_packet packet = {
		.type = SR_DF_ANALOG,
		.payload = &analog};

	sr_session_send(sdi, &packet);

	g_free(float_data);
}

#if 0
/* 数据读取线程（旧 CH375 轮询实现）。
 * libusb 路径已停用：数据改由 ch32h417_handle_stream_data() 回调处理，
 * 这里仅保留作参考。 */
static gpointer data_read_thread(gpointer arg)
{
	struct sr_dev_inst *sdi = arg;
	struct dev_context *devc = sdi->priv;
	unsigned long pipe_num;
	unsigned long transfer_count, total_data_len;
	unsigned long length;
	uint8_t *buffer;
	size_t unitsize;
	unsigned int num_samples;
	int trigger_offset, pre_trigger_samples, cur_sample_count, processed_samples;
	int no_data_count = 0;
	int64_t no_data_timeout_ms = 500; /* 500ms无数据超时 */

	pipe_num = (devc->mode == MODE_LOGIC_ANALYZER) ? PIPE_LOGIC_DATA : PIPE_ADC_DATA;

	if (devc->mode == MODE_LOGIC_ANALYZER)
		unitsize = (devc->num_channels == 16) ? 2 : 1;
	else
		unitsize = (devc->adc_width == ADC_WIDTH_10BIT) ? 2 : 1;

	buffer = g_try_malloc(devc->buffer_size);
	if (!buffer) {
		sr_err("Failed to allocate read buffer");
		return NULL;
	}

	sr_dbg("Data read thread started, pipe=%lu, buffer_size=%zu",
		   pipe_num, devc->buffer_size);
	
	int64_t last_query_time = g_get_monotonic_time();
	int64_t current_time = last_query_time;
	while (!devc->acq_aborted) {
		processed_samples = 0;
		current_time = g_get_monotonic_time();

		/* 查询缓冲数据 */
		if (!ch375_query_buf_upload_ex(devc->device_index, pipe_num,
									   &transfer_count, &total_data_len)) {
			/* 查询失败，短暂等待后重试 */
			sr_warn("Failed to query buffer upload, retrying in 1ms");
			g_usleep(1000);
			continue;
		}

		if (transfer_count == 0) {
			/* 没有数据，检查是否设备已停止 */
			/* 计算无数据时间 */
			int64_t no_data_time_ms = (current_time - last_query_time) / 1000;
			if (no_data_time_ms >= no_data_timeout_ms) {
				send_stop_command(sdi);
				/* 超时无数据，设备可能已停止采集 */
				sr_info("No data for %d ms, device may have stopped", no_data_timeout_ms);
				g_free(buffer);
				/* 设置标志表示线程正在退出，定时器回调会处理停止 */
				g_mutex_lock(&devc->mutex);
				devc->acq_aborted = TRUE;
				g_mutex_unlock(&devc->mutex);
				sr_dbg("data_read_thread EXIT (timeout)");
				return NULL;
			}
			g_usleep(1000);
			continue;
		}

		/* 有数据，重置计数器 */
		no_data_count = 0;
		last_query_time = current_time;

		/* 读取数据 */
		length = devc->buffer_size;
		if (!ch375_read_endpoint(devc->device_index, pipe_num, buffer, &length)) {
			sr_warn("Failed to read data from pipe %lu", pipe_num);
			g_usleep(1000);
			continue;
		}

		if (length == 0) {
			g_usleep(1000);
			continue;
		}

		sr_dbg("Read %lu bytes from pipe %lu", length, pipe_num);

		cur_sample_count = length / unitsize;

		/* 触发处理 */
	check_trigger:
		g_mutex_lock(&devc->mutex);

		if (devc->trigger_fired) {
			if (!devc->limit_samples || devc->sent_samples < devc->limit_samples) {
				/* Send the incoming transfer to the session bus. */
				num_samples = cur_sample_count - processed_samples;
				if (devc->limit_samples && devc->sent_samples + num_samples > devc->limit_samples)
					num_samples = devc->limit_samples - devc->sent_samples;

				devc->send_data_proc(sdi, (uint8_t *)buffer + processed_samples * unitsize,
					num_samples * unitsize, unitsize);
				devc->sent_samples += num_samples;
				processed_samples += num_samples;
			}
		} else {
			trigger_offset = soft_trigger_logic_check(devc->stl,
				buffer + processed_samples * unitsize,
				length - processed_samples * unitsize,
				&pre_trigger_samples);
			if (trigger_offset > -1) {
				std_session_send_df_frame_begin(sdi);
				devc->sent_samples += pre_trigger_samples;
				num_samples = cur_sample_count - processed_samples - trigger_offset;
				if (devc->limit_samples &&
						devc->sent_samples + num_samples > devc->limit_samples)
					num_samples = devc->limit_samples - devc->sent_samples;

				devc->send_data_proc(sdi, (uint8_t *)buffer
						+ processed_samples * unitsize
						+ trigger_offset * unitsize,
						num_samples * unitsize, unitsize);
				devc->sent_samples += num_samples;
				processed_samples += trigger_offset + num_samples;

				devc->trigger_fired = TRUE;
			}
		}
		g_mutex_unlock(&devc->mutex);

		/* 检查采样限制 */
		const int frame_ended = devc->limit_samples && (devc->sent_samples >= devc->limit_samples);
		const int final_frame = devc->limit_frames && (devc->num_frames >= (devc->limit_frames - 1));

		if (frame_ended) {
			devc->num_frames++;
			devc->sent_samples = 0;
			devc->trigger_fired = FALSE;
			std_session_send_df_frame_end(sdi);

			/* There may be another trigger in the remaining data, go back and check for it */
			if (processed_samples < cur_sample_count) {
				/* Reset the trigger stage */
				if (devc->stl)
					devc->stl->cur_stage = 0;
				else {
					std_session_send_df_frame_begin(sdi);
					devc->trigger_fired = TRUE;
				}
				if (!final_frame)
					goto check_trigger;
			}
		}
		if (frame_ended && final_frame) {
			send_stop_command(sdi);

			g_mutex_lock(&devc->mutex);
			devc->acq_aborted = TRUE;
			g_mutex_unlock(&devc->mutex);
			g_free(buffer);
			sr_dbg("data_read_thread EXIT (frame limit)");
			return NULL;
		}

		// if (devc->limit_samples && devc->sent_samples >= devc->limit_samples) {
		// 	devc->num_frames++;
		// 	devc->sent_samples = 0;
		// 	devc->trigger_fired = FALSE;

		// 	if (devc->stl)
		// 		devc->stl->cur_stage = 0;

		// 	if (devc->limit_frames && devc->num_frames >= devc->limit_frames) {
		// 		// g_thread_try_new("stop_cmd", stop_command_thread_func, (gpointer)sdi, NULL);
		// 		send_stop_command(sdi);

		// 		g_mutex_lock(&devc->mutex);
		// 		devc->acq_aborted = TRUE;
		// 		g_mutex_unlock(&devc->mutex);
		// 		g_free(buffer);
		// 		sr_dbg("data_read_thread EXIT (frame limit)");
		// 		return NULL;	
		// 	}
		// }
	}

	g_free(buffer);
	sr_dbg("Data read thread exiting");

	return NULL;
}
#endif  /* 0 — 旧 CH375 轮询读取线程 */

/*
 * 流式数据回调（取代读取线程）。
 * 由 ch32_usb.c 的 transfer 完成回调在事件循环线程中调用；
 * 触发 / 限长 / 分帧逻辑与参考实现 data_read_thread 主体保持一致。
 */
SR_PRIV void ch32h417_handle_stream_data(struct sr_dev_inst *sdi,
						 const uint8_t *data, size_t length)
{
	struct dev_context *devc = sdi->priv;
	size_t unitsize;
	unsigned int num_samples;
	int trigger_offset, pre_trigger_samples, cur_sample_count;
	int processed_samples = 0;
	const uint8_t *buffer = data;

	if (!devc || !buffer || length == 0)
		return;

	if (devc->mode == MODE_LOGIC_ANALYZER)
		unitsize = (devc->num_channels == 16) ? 2 : 1;
	else
		unitsize = (devc->adc_width == ADC_WIDTH_10BIT) ? 2 : 1;

	if (unitsize == 0)
		return;

	cur_sample_count = length / unitsize;
	if (cur_sample_count == 0)
		return;

check_trigger:
	g_mutex_lock(&devc->mutex);

	if (devc->trigger_fired) {
		if (!devc->limit_samples || devc->sent_samples < devc->limit_samples) {
			/* Send the incoming transfer to the session bus. */
			num_samples = cur_sample_count - processed_samples;
			if (devc->limit_samples && devc->sent_samples + num_samples > devc->limit_samples)
				num_samples = devc->limit_samples - devc->sent_samples;

			devc->send_data_proc(sdi, (uint8_t *)buffer + processed_samples * unitsize,
				num_samples * unitsize, unitsize);
			devc->sent_samples += num_samples;
			processed_samples += num_samples;
		}
	} else {
		trigger_offset = soft_trigger_logic_check(devc->stl,
			(uint8_t *)buffer + processed_samples * unitsize,
			length - processed_samples * unitsize,
			&pre_trigger_samples);
		if (trigger_offset > -1) {
			std_session_send_df_frame_begin(sdi);
			devc->sent_samples += pre_trigger_samples;
			num_samples = cur_sample_count - processed_samples - trigger_offset;
			if (devc->limit_samples &&
					devc->sent_samples + num_samples > devc->limit_samples)
				num_samples = devc->limit_samples - devc->sent_samples;

			devc->send_data_proc(sdi, (uint8_t *)buffer
					+ processed_samples * unitsize
					+ trigger_offset * unitsize,
					num_samples * unitsize, unitsize);
			devc->sent_samples += num_samples;
			processed_samples += trigger_offset + num_samples;

			devc->trigger_fired = TRUE;
		}
	}
	g_mutex_unlock(&devc->mutex);

	/* 检查采样限制 */
	{
		const int frame_ended = devc->limit_samples && (devc->sent_samples >= devc->limit_samples);
		const int final_frame = devc->limit_frames && (devc->num_frames >= (devc->limit_frames - 1));

		if (frame_ended) {
			devc->num_frames++;
			devc->sent_samples = 0;
			devc->trigger_fired = FALSE;
			std_session_send_df_frame_end(sdi);

			/* 剩余数据里可能还有下一个触发，回头再查一次 */
			if (processed_samples < cur_sample_count) {
				if (devc->stl)
					devc->stl->cur_stage = 0;
				else {
					std_session_send_df_frame_begin(sdi);
					devc->trigger_fired = TRUE;
				}
				if (!final_frame)
					goto check_trigger;
			}
		}
		if (frame_ended && final_frame) {
			/* 不要在这里发停止命令、也不要清 acq_aborted：这里跑在会话
			 * 运行线程的 transfer 回调里，libusb 事件处理正外于栈上。
			 * 发停止命令会重入 libusb_handle_events_*（尤其是 0xA3 超时 /
			 * 设备离线时），把会话提前跑完——“不能重新开始运行中的会话”。
			 * 只置 acq_aborted，由 acquisition_check_cb 在主循环轮次里
			 * 统一走停止路径（会发停止命令并等待响应）。 */
			g_mutex_lock(&devc->mutex);
			devc->acq_aborted = TRUE;
			g_mutex_unlock(&devc->mutex);
			sr_dbg("stream data: frame limit reached, asking session to stop");
			return;
		}
	}
}

/*
 * 结束采集。
 *
 * 调用点只有两处，且都在会话上下文（会话主循环）里，不在 libusb 的
 * transfer 回调栈上：
 *   - acquisition_check_cb（acq_aborted 后 5 ms 内）
 *   - sr_session_stop() → session_stop_sync()
 * 所以这里可以同步发命令、同步等 transfer 回收。
 *
 * 顺序有硬性要求：
 *   1) 先发 0xA3 停设备。设备在采集中会把缓存剩余数据一次性灌出来，
 *      先断流就再也等不到停止命令的响应，而且会让下一次采集的 bulk OUT
 *      排在残余数据后面直到超时。
 *   2) 再停流：取消在途 transfer 并等它们回调完（fd2aa1e7 的 UAF 修复）。
 *   3) 然后把本驱动登记的 USB 事件源从会话登记表里摘掉——会话只在
 *      “登记表变空”时才会挂 stop_check_later()，这是收会话的唯一入口。
 *      先停流再摘源：停流期间还要靠这个源（或这里的自泵）把取消回调
 *      派发完。
 *   4) 最后发 DF_END。
 * 定时器源由 acquisition_check_cb 在返回前自己摘（见那里的注释）。
 */
static void finish_acquisition(struct sr_dev_inst *sdi)
{
	struct dev_context *devc = sdi->priv;

	/* 1) 停设备 */
	send_stop_command(sdi);

	g_mutex_lock(&devc->mutex);
	devc->acq_aborted = TRUE;
	g_mutex_unlock(&devc->mutex);

	/* 2) 停流并回收在途 transfer（最多等 1s，超时宁可泄漏不 UAF） */
	ch32_usb_stream_stop(sdi, TRUE);

	/* 3) 摘掉 USB 事件源：登记表变空后会话才会收尾 */
	if (devc->sr_ctx)
		usb_source_remove(sdi->session, devc->sr_ctx);

	/* 4) 结束包 */
	std_session_send_df_end(sdi);

	if (devc->stl) {
		soft_trigger_logic_free(devc->stl);
		devc->stl = NULL;
	}
	if (devc->logic_buffer) {
		g_free(devc->logic_buffer);
		devc->logic_buffer = NULL;
	}
	if (devc->analog_buffer) {
		g_free(devc->analog_buffer);
		devc->analog_buffer = NULL;
	}

	sr_dbg("finish_acquisition done");
}

static void ch32h417_flush_cmd_endpoint(const struct sr_dev_inst *sdi)
{
	/* 清空 EP1 IN 上设备端尚未被取走的命令响应残留。
	 * （WeActStudio 的 ch32h417_flush_cmd_endpoint 补丁，改用 libusb
	 *  短超时读实现，见 ch32_usb_cmd_flush()。） */
	struct dev_context *devc = sdi->priv;

	g_rec_mutex_lock(&devc->cmd_mutex);
	ch32_usb_cmd_flush((struct sr_dev_inst *)sdi);
	g_rec_mutex_unlock(&devc->cmd_mutex);
	g_usleep(1000);
}

/*
 * 开始采集
 */
SR_PRIV int ch32h417_acquisition_start(const struct sr_dev_inst *sdi)
{
	struct dev_context *devc;
	struct sr_trigger *trigger;
	unsigned long pipe_num;
	int ret;

	devc = sdi->priv;

	/* acq_aborted 最先复位：数据回调（ch32h417_handle_stream_data）会置它，
	 * 一旦复位得比这里晚，上一轮残留的延迟停止就会落到新一轮采集上，表现为
	 * “采了一次却收不到数据”。 */
	devc->sent_samples = 0;
	devc->acq_aborted = FALSE;
	devc->num_frames = 0;

	/* 清空命令端点残留（WeActStudio 的 flush 补丁） */
	sr_info("Flushing cmd endpoint...");
	ch32h417_flush_cmd_endpoint(sdi);

	/* 注：原 CH375 的"缓冲上传"配置在 libusb 路径下由
	 * ch32_usb_stream_start()（异步 transfer 环）取代，见本函数末尾。 */

	/* 下面整串“预停 → 设参数 → 启动”必须在同一个命令通道占用里发完：
	 * 上一轮若还有结束路径在会话运行线程里发停止命令，先等它收尾，
	 * 不能两边的请求/响应穿插。 */
	g_rec_mutex_lock(&devc->cmd_mutex);

	/* 配置通道 */
	if (devc->mode == MODE_LOGIC_ANALYZER)
	{
		pipe_num = PIPE_LOGIC_DATA;
		/* 先发送停止命令，确保设备处于空闲状态 */
		ret = ch32h417_stop_logic(sdi);
		if (ret != SR_OK)
		{
			sr_warn("Pre-stop logic command failed, continuing anyway...");
		}

		/* 设置逻辑分析仪参数 */
		ret = ch32h417_set_logic_params(sdi);
		if (ret != SR_OK)
		{
			sr_err("Failed to set logic params.");
			return ret;
		}

		/* 测试验证命令 */
		// {
		// 	uint8_t width, div, level;
		// 	int test_failed = 0;

		// 	/* 测试 A4: 获取逻辑分析仪参数 */
		// 	ret = ch32h417_get_logic_params(sdi, &width, &div);
		// 	if (ret == SR_OK) {
		// 		sr_info("Verify A4: width=0x%02x, div=%d (expect width=0x%02x)",
		// 			width, div, devc->sample_width);
		// 		if (width != devc->sample_width) {
		// 			sr_warn("A4 verification: width mismatch!");
		// 			test_failed = 1;
		// 		}
		// 	} else {
		// 		sr_err("A4 command failed!");
		// 		test_failed = 1;
		// 	}
		// }

		/* 开始逻辑分析仪采集 */
		ret = ch32h417_start_logic(sdi);
		if (ret != SR_OK)
		{
			sr_err("Failed to start logic acquisition.");
			return ret;
		}
	}
	else
	{
		pipe_num = PIPE_ADC_DATA;

		sr_dbg("ADC mode: initializing enabled_analog_channels");
		sr_dbg("  sdi->channels = %p", sdi->channels);

		if (devc->enabled_analog_channels)
			g_slist_free(devc->enabled_analog_channels);
		devc->enabled_analog_channels = NULL;

		/*
		 * 参考 WeActStudio.U3LogicAnalyzer doc/protocol.md §3.2：
		 * 两个模拟通道受 DMA 配置限制不能同时采集，硬件一次只能采一路
		 * （CMD_SET_ADC_CHANNEL 选 0/1），0x83 上每样本 1 字节(8bit) 或
		 * 2 字节(10bit)，流里没有通道标记。
		 *
		 * 单一事实来源是 devc->adc_channel（SR_CONF_ADC_CHANNEL）：
		 * 参考项目 channels.cpp 在切换 ADC 通道时互斥地启用 A0/A1 并下发
		 * SR_CONF_ADC_CHANNEL，驱动层面 enabled_analog_channels 恒为 1。
		 * 下游 AnalogSnapshot::append_payload 按 meaning->channels 拆包：
		 * 若这里声明多个通道而 data 只有单通道样本，会被当成多通道交织
		 * 而越界读取，波形错乱。故这里始终只声明 adc_channel 对应的那一路，
		 * 并把 sdi->channels 的 enabled 同步成互斥状态。
		 *
		 * 之前"取 UI 第一个 enabled 通道反推 adc_channel"的做法会覆盖
		 * 用户在设备选项里选的 ADC Channel，导致选 A1 时仍采 A0。
		 */
		struct sr_channel *target = NULL;
		int target_ordinal = (int)devc->adc_channel;
		int analog_ordinal = 0;
		int enabled_analog = 0;
		for (GSList *l = sdi->channels; l; l = l->next) {
			struct sr_channel *ch = l->data;
			sr_dbg("  channel %p: type=%d, enabled=%d", ch, ch->type, ch->enabled);
			if (ch->type != SR_CHANNEL_ANALOG)
				continue;
			if (ch->enabled)
				enabled_analog++;
			if (analog_ordinal == target_ordinal)
				target = ch;
			analog_ordinal++;
		}

		if (!target) {
			sr_err("ADC mode: SR_CONF_ADC_CHANNEL=%d has no matching analog channel.",
				target_ordinal);
			return SR_ERR_ARG;
		}

		if (enabled_analog != 1 || !target->enabled) {
			sr_warn("ADC mode: %d analog channels enabled while hardware "
				"adc_channel=%d ('%s'); enforcing single-channel selection.",
				enabled_analog, target_ordinal, target->name);
			analog_ordinal = 0;
			for (GSList *l = sdi->channels; l; l = l->next) {
				struct sr_channel *ch = l->data;
				if (ch->type != SR_CHANNEL_ANALOG)
					continue;
				ch->enabled = (analog_ordinal == target_ordinal) ? TRUE : FALSE;
				analog_ordinal++;
			}
		}

		devc->enabled_analog_channels = g_slist_append(
			devc->enabled_analog_channels, target);
		int analog_count = 1;

		sr_dbg("  enabled_analog_channels count = %d (channel '%s', "
			"hardware adc_channel=%d)",
			analog_count, target->name, (int)devc->adc_channel);

		ret = ch32h417_stop_adc(sdi);
		if (ret != SR_OK)
		{
			sr_warn("Pre-stop ADC command failed, continuing anyway...");
		}

		ret = ch32h417_set_adc_params(sdi);
		if (ret != SR_OK)
		{
			sr_err("Failed to set ADC params.");
			return ret;
		}

		ret = ch32h417_set_adc_channel(sdi);
		if (ret != SR_OK)
		{
			sr_err("Failed to set ADC channel.");
			return ret;
		}

		/* 开始ADC采集 */
		ret = ch32h417_start_adc(sdi);
		if (ret != SR_OK)
		{
			sr_err("Failed to start ADC acquisition.");
			return ret;
		}

		devc->analog_buffer = g_try_malloc(
			sizeof(float) * devc->limit_samples);
	}

	g_rec_mutex_unlock(&devc->cmd_mutex);

	/* 每轮采集都从干净状态开始（两行与函数开头重复，保留为防御） */
	devc->sent_samples = 0;
	devc->num_frames = 0;

	/* 设置触发。
	 *
	 * sr_session_trigger_get() 返回 struct sr_trigger *（{char *name;
	 * GSList *stages}），不是 GSList。因此判空必须看 trigger->stages：
	 * 曾经用过的 g_slist_length(trigger) > 0 把 sr_trigger 的地址当链表
	 * 节点解引用（实测 GLib 2.90 下空 trigger 得 1、单 stage 得 2），
	 * 判据恒真，是类型误用。此处与 kingst-la2016 采用同一判据。
	 *
	 * 注意当前并不改变实机行为：应用在没有配置触发时调用的是
	 * sr_session_trigger_set(session, NULL)（sessionstatecontext.cpp），
	 * 所以 trigger 本身为 NULL，两种写法都在第一个 && 处短路，走 else。
	 * 只有在“传入非 NULL 但 stages == NULL 的 trigger 对象”时，旧判据
	 * 才真正失效——那时旧代码会进软触发分支并置 trigger_fired = FALSE，
	 * 而空 trigger 永不匹配，结果是一包数据都不发；本判据不会。
	 *
	 * 另注：应用侧“第二轮及以后采集无数据”的真实成因是会话停止后
	 * 收不了尾（见 feecf77c）以及会话线程完成标志竞态，与本判据无关。 */
	if ((trigger = sr_session_trigger_get(sdi->session)) &&
	    trigger->stages)
	{
		int pre_trigger_samples = 0;
		if (devc->limit_samples > 0)
			pre_trigger_samples = (devc->capture_ratio * devc->limit_samples) / 100;
		devc->stl = soft_trigger_logic_new(sdi, trigger, pre_trigger_samples);
		if (!devc->stl)
			return SR_ERR_MALLOC;
		devc->trigger_fired = FALSE;
	}
	else
	{
		devc->trigger_fired = TRUE;
	}

	if (devc->mode == MODE_LOGIC_ANALYZER)
	{
		devc->send_data_proc = la_send_data_proc;
	}
	else
	{
		devc->send_data_proc = adc_send_data_proc;
	}

	g_mutex_lock(&devc->mutex);
	devc->acq_aborted = FALSE;
	g_mutex_unlock(&devc->mutex);

	/* 启动 EP2/EP3 上的异步 bulk 流。事件由会话事件源 (usb_source_add)
	 * 驱动 ch32_usb_event()；数据在 transfer 完成回调中交给
	 * ch32h417_handle_stream_data() 处理（取代原读取线程）。 */
	{
		uint8_t stream_ep = (pipe_num == PIPE_LOGIC_DATA) ?
				CH32_EP_LOGIC_IN : CH32_EP_ADC_IN;
		if (ch32_usb_stream_start((struct sr_dev_inst *)sdi, stream_ep) != SR_OK) {
			sr_err("Failed to start USB stream.");
			send_stop_command(sdi);
			return SR_ERR;
		}
	}
	if (usb_source_add(sdi->session, devc->sr_ctx, 5, ch32_usb_event,
			(void *)sdi) != SR_OK)
		sr_err("Failed to register USB event source.");

	std_session_send_df_header(sdi);

	/* 添加定时器回调，用于检查采集状态并在主线程中停止采集 */
	sr_session_source_add(sdi->session, -1, 0, 5,
		acquisition_check_cb, (void *)sdi);

	return SR_OK;
}

/*
 * 停止采集
 */
SR_PRIV int ch32h417_acquisition_stop(const struct sr_dev_inst *sdi)
{
	finish_acquisition((struct sr_dev_inst *)sdi);
	return SR_OK;
}
