#ifndef OTA_MANAGER_H
#define OTA_MANAGER_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    OTA_IDLE = 0,
    OTA_NOTIFIED,
    OTA_VALIDATING,
    OTA_READY,
    OTA_DOWNLOADING,
    OTA_VERIFYING,
    OTA_WRITING,
    OTA_PENDING_REBOOT,
    OTA_SUCCESS,
    OTA_REJECTED,
    OTA_UNSUPPORTED_PROTOCOL,
    OTA_FAILED
} OtaState;

typedef struct {
    char id[64];
    int code;
    char message[128];
    char version[32];
    char module[32];
    char sign_method[16];
    char md5[40];
    char sign[80];
    char url[256];
    char ext_data[128];
    uint32_t size;
    uint8_t is_diff;
    uint64_t received_at_ms;
    char raw_payload[1024];
} OtaUpgradeTask;

typedef void (*OtaProgressCallback)(const char *request_id,
                                    int step,
                                    const char *description,
                                    const char *module);

void ota_manager_init(void);
void ota_manager_reset_task(void);
bool ota_manager_has_pending_task(void);
bool ota_manager_has_executable_task(void);
OtaState ota_manager_get_state(void);
const OtaUpgradeTask *ota_manager_get_current_task(void);
void ota_manager_mark_state(OtaState state);
void ota_manager_store_task(const OtaUpgradeTask *task);
bool ota_manager_parse_upgrade_message(const char *payload,
                                       OtaUpgradeTask *task,
                                       char *error_msg,
                                       size_t error_msg_size);
bool ota_manager_validate_task(const OtaUpgradeTask *task,
                               char *error_msg,
                               size_t error_msg_size,
                               int *error_step);
bool ota_manager_save_pending_result(const OtaUpgradeTask *task);
bool ota_manager_clear_pending_result(void);
bool ota_manager_check_pending_result(OtaProgressCallback progress_cb,
                                      OtaProgressCallback result_cb);
bool ota_manager_execute_https(OtaProgressCallback progress_cb,
                               OtaProgressCallback result_cb);

#ifdef __cplusplus
}
#endif

#endif
