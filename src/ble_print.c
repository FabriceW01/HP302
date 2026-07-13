//NimBLE GATT server exposing the two buttons and the nozzle data characteristic.

#include <string.h>
#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "nvs_flash.h"

#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/ble_uuid.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

#include "ble_print.h"

static const char *TAG = "ble_print";

#define BLE_DEVICE_NAME "HP302-Printer"

//Service:   5eaf0001-9c11-4b3e-8a5c-1d3e5f7a9b21
//Button 1:  5eaf0002-9c11-4b3e-8a5c-1d3e5f7a9b21
//Button 2:  5eaf0003-9c11-4b3e-8a5c-1d3e5f7a9b21
//Nozzles:   5eaf0004-9c11-4b3e-8a5c-1d3e5f7a9b21
#define PRINT_UUID128(val16) BLE_UUID128_INIT( \
	0x21, 0x9b, 0x7a, 0x5f, 0x3e, 0x1d, 0x5c, 0x8a, \
	0x3e, 0x4b, 0x11, 0x9c, (val16), 0x00, 0xaf, 0x5e)

static const ble_uuid128_t svc_uuid       = PRINT_UUID128(0x01);
static const ble_uuid128_t chr_btn1_uuid  = PRINT_UUID128(0x02);
static const ble_uuid128_t chr_btn2_uuid  = PRINT_UUID128(0x03);
static const ble_uuid128_t chr_noz_uuid   = PRINT_UUID128(0x04);

static uint16_t chr_btn_val_handle[2];
static uint16_t chr_noz_val_handle;

static uint16_t conn_handle_cur = BLE_HS_CONN_HANDLE_NONE;
static bool btn_notify_enabled[2] = {false, false};
static volatile bool ble_error = false;

static uint8_t btn_state[2] = {0, 0};
static uint8_t nozzle_data[BLE_PRINT_NOZZLE_DATA_LEN];
//Guards nozzle_data: written from the NimBLE host task, read from the print task.
static portMUX_TYPE nozzle_mux = portMUX_INITIALIZER_UNLOCKED;

static uint8_t own_addr_type;

static void start_advertising(void);

static int gatt_access_cb(uint16_t conn_handle, uint16_t attr_handle,
		struct ble_gatt_access_ctxt *ctxt, void *arg) {
	int id = (int)(intptr_t)arg; //0/1 = buttons, 2 = nozzle data

	switch (ctxt->op) {
	case BLE_GATT_ACCESS_OP_READ_CHR:
		if (id == 0 || id == 1) {
			if (os_mbuf_append(ctxt->om, &btn_state[id], 1) != 0) {
				return BLE_ATT_ERR_INSUFFICIENT_RES;
			}
			return 0;
		} else {
			uint8_t tmp[BLE_PRINT_NOZZLE_DATA_LEN];
			ble_print_get_nozzle_data(tmp);
			if (os_mbuf_append(ctxt->om, tmp, sizeof(tmp)) != 0) {
				return BLE_ATT_ERR_INSUFFICIENT_RES;
			}
			return 0;
		}

	case BLE_GATT_ACCESS_OP_WRITE_CHR: {
		if (id != 2) {
			return BLE_ATT_ERR_WRITE_NOT_PERMITTED;
		}
		uint16_t len = OS_MBUF_PKTLEN(ctxt->om);
		if (len != BLE_PRINT_NOZZLE_DATA_LEN) {
			ESP_LOGW(TAG, "Nozzle write with bad length %d (expected %d)", len, BLE_PRINT_NOZZLE_DATA_LEN);
			return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
		}
		uint8_t tmp[BLE_PRINT_NOZZLE_DATA_LEN];
		uint16_t copied;
		if (ble_hs_mbuf_to_flat(ctxt->om, tmp, sizeof(tmp), &copied) != 0 || copied != sizeof(tmp)) {
			return BLE_ATT_ERR_UNLIKELY;
		}
		portENTER_CRITICAL(&nozzle_mux);
		memcpy(nozzle_data, tmp, sizeof(nozzle_data));
		portEXIT_CRITICAL(&nozzle_mux);
		return 0;
	}

	default:
		return BLE_ATT_ERR_UNLIKELY;
	}
}

static const struct ble_gatt_svc_def gatt_svcs[] = {
	{
		.type = BLE_GATT_SVC_TYPE_PRIMARY,
		.uuid = &svc_uuid.u,
		.characteristics = (struct ble_gatt_chr_def[]) {
			{
				.uuid = &chr_btn1_uuid.u,
				.access_cb = gatt_access_cb,
				.arg = (void*)0,
				.flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
				.val_handle = &chr_btn_val_handle[0],
			}, {
				.uuid = &chr_btn2_uuid.u,
				.access_cb = gatt_access_cb,
				.arg = (void*)1,
				.flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
				.val_handle = &chr_btn_val_handle[1],
			}, {
				.uuid = &chr_noz_uuid.u,
				.access_cb = gatt_access_cb,
				.arg = (void*)2,
				.flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP,
				.val_handle = &chr_noz_val_handle,
			}, {
				0, //no more characteristics
			}
		},
	},
	{
		0, //no more services
	},
};

static int gap_event_cb(struct ble_gap_event *event, void *arg) {
	switch (event->type) {
	case BLE_GAP_EVENT_CONNECT:
		if (event->connect.status == 0) {
			ESP_LOGI(TAG, "Central connected; conn_handle=%d", event->connect.conn_handle);
			conn_handle_cur = event->connect.conn_handle;
		} else {
			ESP_LOGW(TAG, "Connection failed; status=%d", event->connect.status);
			start_advertising();
		}
		return 0;

	case BLE_GAP_EVENT_DISCONNECT:
		ESP_LOGI(TAG, "Central disconnected; reason=%d", event->disconnect.reason);
		conn_handle_cur = BLE_HS_CONN_HANDLE_NONE;
		btn_notify_enabled[0] = false;
		btn_notify_enabled[1] = false;
		start_advertising();
		return 0;

	case BLE_GAP_EVENT_ADV_COMPLETE:
		start_advertising();
		return 0;

	case BLE_GAP_EVENT_SUBSCRIBE:
		for (int i = 0; i < 2; i++) {
			if (event->subscribe.attr_handle == chr_btn_val_handle[i]) {
				btn_notify_enabled[i] = event->subscribe.cur_notify;
			}
		}
		return 0;

	default:
		return 0;
	}
}

static void start_advertising(void) {
	struct ble_hs_adv_fields fields;
	memset(&fields, 0, sizeof(fields));
	fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
	fields.name = (uint8_t*)BLE_DEVICE_NAME;
	fields.name_len = strlen(BLE_DEVICE_NAME);
	fields.name_is_complete = 1;

	int rc = ble_gap_adv_set_fields(&fields);
	if (rc != 0) {
		ESP_LOGE(TAG, "ble_gap_adv_set_fields failed; rc=%d", rc);
		ble_error = true;
		return;
	}

	struct ble_gap_adv_params adv_params;
	memset(&adv_params, 0, sizeof(adv_params));
	adv_params.conn_mode = BLE_GAP_CONN_MODE_UND;
	adv_params.disc_mode = BLE_GAP_DISC_MODE_GEN;

	rc = ble_gap_adv_start(own_addr_type, NULL, BLE_HS_FOREVER,
			&adv_params, gap_event_cb, NULL);
	if (rc != 0 && rc != BLE_HS_EALREADY) {
		ESP_LOGE(TAG, "ble_gap_adv_start failed; rc=%d", rc);
		ble_error = true;
		return;
	}
	ESP_LOGI(TAG, "Advertising as \"%s\"", BLE_DEVICE_NAME);
}

static void on_host_sync(void) {
	int rc = ble_hs_util_ensure_addr(0);
	if (rc != 0) {
		ESP_LOGE(TAG, "ble_hs_util_ensure_addr failed; rc=%d", rc);
		ble_error = true;
		return;
	}
	rc = ble_hs_id_infer_auto(0, &own_addr_type);
	if (rc != 0) {
		ESP_LOGE(TAG, "ble_hs_id_infer_auto failed; rc=%d", rc);
		ble_error = true;
		return;
	}
	start_advertising();
}

static void on_host_reset(int reason) {
	ESP_LOGE(TAG, "NimBLE host reset; reason=%d", reason);
	ble_error = true;
}

static void nimble_host_task(void *param) {
	nimble_port_run(); //returns when nimble_port_stop() is called
	nimble_port_freertos_deinit();
}

esp_err_t ble_print_init(void) {
	esp_err_t ret = nvs_flash_init();
	if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
		ESP_ERROR_CHECK(nvs_flash_erase());
		ret = nvs_flash_init();
	}
	if (ret != ESP_OK) return ret;

	ret = nimble_port_init();
	if (ret != ESP_OK) {
		ESP_LOGE(TAG, "nimble_port_init failed; err=%d", ret);
		return ret;
	}

	ble_hs_cfg.sync_cb = on_host_sync;
	ble_hs_cfg.reset_cb = on_host_reset;

	ble_svc_gap_init();
	ble_svc_gatt_init();

	int rc = ble_gatts_count_cfg(gatt_svcs);
	if (rc != 0) return ESP_FAIL;
	rc = ble_gatts_add_svcs(gatt_svcs);
	if (rc != 0) return ESP_FAIL;
	rc = ble_svc_gap_device_name_set(BLE_DEVICE_NAME);
	if (rc != 0) return ESP_FAIL;

	nimble_port_freertos_init(nimble_host_task);
	return ESP_OK;
}

bool ble_print_is_connected(void) {
	return conn_handle_cur != BLE_HS_CONN_HANDLE_NONE;
}

bool ble_print_has_error(void) {
	return ble_error;
}

void ble_print_set_button_state(int btn, bool pressed) {
	if (btn < 0 || btn > 1) return;
	uint8_t val = pressed ? 1 : 0;
	if (btn_state[btn] == val) return;
	btn_state[btn] = val;

	if (conn_handle_cur != BLE_HS_CONN_HANDLE_NONE && btn_notify_enabled[btn]) {
		struct os_mbuf *om = ble_hs_mbuf_from_flat(&val, 1);
		if (om != NULL) {
			ble_gatts_notify_custom(conn_handle_cur, chr_btn_val_handle[btn], om);
		}
	}
}

void ble_print_get_nozzle_data(uint8_t *buf) {
	portENTER_CRITICAL(&nozzle_mux);
	memcpy(buf, nozzle_data, BLE_PRINT_NOZZLE_DATA_LEN);
	portEXIT_CRITICAL(&nozzle_mux);
}
