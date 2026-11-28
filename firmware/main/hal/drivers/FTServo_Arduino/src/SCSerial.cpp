/*
 * SCSerial.cpp
 * 飞特串行舵机硬件接口层程序
 * 日期: 2024.4.2
 * 作者:
 */

#include "SCSerial.h"

#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"

static const char *TAG = "FT_SCSerial";

SCSerial::SCSerial()
{
	IOTimeOut = 10;
	uart_num = UART_NUM_MAX;
}

SCSerial::SCSerial(u8 End):SCS(End)
{
	IOTimeOut = 10;
	uart_num = UART_NUM_MAX;
}

SCSerial::SCSerial(u8 End, u8 Level):SCS(End, Level)
{
	IOTimeOut = 10;
	uart_num = UART_NUM_MAX;
}

bool SCSerial::begin(uart_port_t uart_num, int baud_rate, int tx_pin, int rx_pin, int buf_size)
{
	this->uart_num = uart_num;

	uart_config_t uart_config = {
		.baud_rate = baud_rate,
		.data_bits = UART_DATA_8_BITS,
		.parity = UART_PARITY_DISABLE,
		.stop_bits = UART_STOP_BITS_1,
		.flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
		.rx_flow_ctrl_thresh = 0,
		.source_clk = UART_SCLK_DEFAULT,
	};

	esp_err_t ret = uart_driver_install(uart_num, buf_size, buf_size, 0, NULL, 0);
	if (ret != ESP_OK) {
		ESP_LOGE(TAG, "Failed to install UART driver: %s", esp_err_to_name(ret));
		return false;
	}

	ret = uart_param_config(uart_num, &uart_config);
	if (ret != ESP_OK) {
		ESP_LOGE(TAG, "Failed to configure UART: %s", esp_err_to_name(ret));
		uart_driver_delete(uart_num);
		this->uart_num = UART_NUM_MAX;
		return false;
	}

	ret = uart_set_pin(uart_num, tx_pin, rx_pin, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
	if (ret != ESP_OK) {
		ESP_LOGE(TAG, "Failed to set UART pins: %s", esp_err_to_name(ret));
		uart_driver_delete(uart_num);
		this->uart_num = UART_NUM_MAX;
		return false;
	}

	return true;
}

void SCSerial::end()
{
	if (uart_num < UART_NUM_MAX) {
		uart_driver_delete(uart_num);
		uart_num = UART_NUM_MAX;
	}
}

int SCSerial::readScsWithTimeout(unsigned char *nDat, int nLen, unsigned long timeoutMs, bool resetOnByte)
{
	if (uart_num >= UART_NUM_MAX || nLen <= 0) {
		return 0;
	}

	int size = 0;
	unsigned char discard[32];
	const int64_t timeoutUs = static_cast<int64_t>(timeoutMs) * 1000;
	int64_t deadlineUs      = esp_timer_get_time() + timeoutUs;

	while (size < nLen) {
		const int remaining = nLen - size;
		unsigned char *dst  = nDat ? (nDat + size) : discard;
		const int maxWant   = nDat ? remaining : static_cast<int>(sizeof(discard));
		const uint32_t want = static_cast<uint32_t>(remaining < maxWant ? remaining : maxWant);

		// Fast non-blocking drain when RX bytes are already buffered
		int got = uart_read_bytes(uart_num, dst, want, 0);
		if (got > 0) {
			size += got;
			if (resetOnByte) {
				deadlineUs = esp_timer_get_time() + timeoutUs;
			}
			continue;
		}

		const int64_t remUs = deadlineUs - esp_timer_get_time();
		if (remUs <= 0) {
			break;
		}

		// Short turnaround poll (~150-1200 us at 1 Mbps + UART rx_tout_thresh) avoids FreeRTOS tick waits on
		// healthy replies; genuine timeouts fall through to blocking uart_read_bytes (>= 1 tick, never vTaskDelay(0)).
		size_t available      = 0;
		const int64_t spinUs  = (remUs < 1500) ? remUs : 1500;
		const int64_t spinEnd = esp_timer_get_time() + spinUs;
		while (true) {
			uart_get_buffered_data_len(uart_num, &available);
			if (available > 0 || esp_timer_get_time() >= spinEnd) {
				break;
			}
			esp_rom_delay_us(20);
		}
		if (available > 0) {
			continue;
		}

		const int64_t remAfterSpinUs = deadlineUs - esp_timer_get_time();
		if (remAfterSpinUs <= 0) {
			break;
		}

		const uint32_t remMs      = static_cast<uint32_t>((remAfterSpinUs + 999) / 1000);
		const TickType_t remTicks = pdMS_TO_TICKS(remMs);
		const TickType_t waitTick = (timeoutMs == 0) ? 0 : (remTicks > 0 ? remTicks : 1);
		got = uart_read_bytes(uart_num, dst, want, waitTick);
		if (got > 0) {
			size += got;
			if (resetOnByte) {
				deadlineUs = esp_timer_get_time() + timeoutUs;
			}
		} else {
			break;
		}
	}

	return size;
}

int SCSerial::readSCS(unsigned char *nDat, int nLen, unsigned long TimeOut)
{
	return readScsWithTimeout(nDat, nLen, TimeOut, false);
}

int SCSerial::readSCS(unsigned char *nDat, int nLen)
{
	return readScsWithTimeout(nDat, nLen, IOTimeOut, true);
}

int SCSerial::writeSCS(unsigned char *nDat, int nLen)
{
	if (uart_num >= UART_NUM_MAX || nDat == NULL) {
		return 0;
	}

	return uart_write_bytes(uart_num, reinterpret_cast<const char *>(nDat), nLen);
}

int SCSerial::writeSCS(unsigned char bDat)
{
	if (uart_num >= UART_NUM_MAX) {
		return 0;
	}

	return uart_write_bytes(uart_num, reinterpret_cast<const char *>(&bDat), 1);
}

void SCSerial::rFlushSCS()
{
	if (uart_num >= UART_NUM_MAX) {
		return;
	}

	uart_flush_input(uart_num);
}

void SCSerial::wFlushSCS()
{
	if (uart_num >= UART_NUM_MAX) {
		return;
	}

	uart_wait_tx_done(uart_num, pdMS_TO_TICKS(100));
}