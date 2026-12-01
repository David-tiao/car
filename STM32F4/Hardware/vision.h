#ifndef GONGCHUANG_VISION_H
#define GONGCHUANG_VISION_H

#include <stddef.h>
#include <stdint.h>
#include "usart.h"

#define VISION_TASK_CODE_SIZE       16U
/* Compatibility size name retained for existing QR callers. */
#ifndef RACE_TASK_CODE_SIZE
#define RACE_TASK_CODE_SIZE          VISION_TASK_CODE_SIZE
#endif

#define VISION_FRAME_MAX             192U
#define VISION_BODY_MAX              128U
#define VISION_LEGACY_LINE_MAX       96U
#define VISION_RX_BUFFER_SIZE        256U
#define VISION_TX_QUEUE_DEPTH        4U
#define VISION_POS_TIMEOUT_MS        450U
#define VISION_ACK_TIMEOUT_MS        1600U
#define VISION_RING_STEP_TIMEOUT_MS  2500U
#define VISION_RING_TOTAL_TIMEOUT_MS 35000U
#define VISION_RING_STABLE_MS        180U
#define VISION_RING_STABLE_COUNT     4U

#define VISION_PING_MS       200U
#define VISION_PEER_TIMEOUT_MS 1000U
#define VISION_RETRY_MS      150U

typedef enum { VISION_TXN_NONE, VISION_TXN_QR, VISION_TXN_CANCEL_QR, VISION_TXN_END, VISION_TXN_PROGRESS } VisionTransaction;

typedef void (*VisionTx)(const uint8_t *data, size_t length, void *user);
typedef void (*VisionStop)(void *user);

typedef enum {
    VISION_IDLE = 0,
    VISION_WAIT_ACK,
    VISION_RUNNING,
    VISION_WAIT_IDLE
} VisionPhase;

typedef enum {
    VISION_RESULT_NONE = 0,
    VISION_RESULT_ARRIVED,
    VISION_RESULT_QR_DONE,
    VISION_RESULT_TIMEOUT,
    VISION_RESULT_CANCELLED,
    VISION_RESULT_ERROR
} VisionResult;

typedef enum {
    VISION_RING_IDLE = 0,
    VISION_RING_WAIT_ACK,
    VISION_RING_WAIT_POS,
    VISION_RING_CALCULATE,
    VISION_RING_MOVING,
    VISION_RING_WAIT_IDLE,
    VISION_RING_SUCCESS,
    VISION_RING_ERROR
} VisionRingState;

typedef struct {
    int16_t dx;
    int16_t dy;
    uint16_t cx;
    uint16_t cy;
    uint8_t target;
    char kind[20];
    uint32_t time_ms;
    uint8_t valid;
} VisionPosition;

typedef struct {
    VisionRingState state;
    uint8_t target;
    uint16_t session_id;
    uint16_t step_id;
    uint8_t good_count;
    uint32_t started_ms;
    uint32_t step_started_ms;
} VisionRingProtocol;

/* Competition observation: monotonically changing request ID in the QR session.
 * status: 0 missing, 1 measured, 2 calibration missing/invalid. */
typedef enum {
    OBS_RAW_SLOT=1, OBS_RAW_CLOSE, OBS_EMPTY_RING, OBS_ROUGH_COLOR,
    OBS_STORE_COLOR, OBS_TRAY_COLOR, OBS_TRAY_EMPTY, OBS_STACK_BASE,
    OBS_STACK_TOP, OBS_HOME
} VisionObsMode;
typedef struct {
    uint16_t session, request;
    uint8_t mode, active, valid, status;
    uint16_t u,v;
    uint32_t time_ms;
} VisionObservation;

typedef struct {
    VisionTx tx;
    VisionStop stop;
    void *user;
    char rx_frame[VISION_FRAME_MAX];
    uint16_t rx_frame_len;
    char legacy_line[VISION_LEGACY_LINE_MAX];
    uint8_t legacy_len;
    uint8_t legacy_collecting;
    uint8_t legacy_dropping;
    volatile uint8_t rx_buffer[VISION_RX_BUFFER_SIZE];
    volatile uint16_t rx_head;
    volatile uint16_t rx_tail;
    volatile uint8_t rx_fault;
    uint8_t uart_byte;
    uint8_t ready;
    uint8_t peer_ready;
    uint32_t peer_epoch;
    uint8_t tx_fault;
    uint8_t rx_seq_valid;
    uint16_t rx_seq;
    uint16_t tx_seq;
    uint8_t tx_active;
    uint8_t tx_head;
    uint8_t tx_tail;
    uint16_t tx_length[VISION_TX_QUEUE_DEPTH];
    uint8_t tx_data[VISION_TX_QUEUE_DEPTH][VISION_FRAME_MAX];
    uint32_t frames_ok;
    uint32_t frames_bad;
    uint32_t last_request_ms;
    uint32_t last_probe_ms, ping_started_ms, last_pong_ms, peer_boot;
    uint16_t ping_token;
    uint8_t monitor_peer, ping_pending;
    VisionTransaction pending;
    uint32_t txn_started_ms, txn_sent_ms;
    char txn_body[48], txn_reply[48];
    uint8_t job_code;
    /* QR session is assigned by STM32 race FSM and echoed by OpenMV V4. */
    uint16_t qr_session;
    VisionPhase phase;
    VisionResult result;
    VisionPosition pos;
    uint8_t qr_ready;
    char qr_code[VISION_TASK_CODE_SIZE];
    char wait_reason[32];
    char last_error[48];
    VisionRingProtocol ring;
    VisionObservation observation;
} VisionContext;

typedef struct {
    char line[VISION_LEGACY_LINE_MAX];
    uint8_t length;
    uint8_t collecting;
    uint8_t dropping;
} RaceVisionDecoder;

void Vision_Init(VisionContext *vision, VisionTx tx, VisionStop stop, void *user);
VisionContext *Vision_GetDefault(void);
uint8_t Vision_UartInit(VisionContext *vision);
void Vision_RxCpltCallback(UART_HandleTypeDef *uart);
void Vision_TxCpltCallback(UART_HandleTypeDef *uart);
void Vision_ErrorCallback(UART_HandleTypeDef *uart);
void Vision_RxByte(VisionContext *vision, uint8_t byte, uint32_t now_ms);
void Vision_Poll(VisionContext *vision, uint32_t now_ms);

int Vision_SendBody(VisionContext *vision, const char *body);
int Vision_SendRaw(VisionContext *vision, const uint8_t *data, size_t length);
int Vision_StartJob(VisionContext *vision, unsigned code, uint32_t now_ms);
int Vision_StartQrJob(VisionContext *vision, uint32_t session, uint32_t now_ms);
int Vision_StartJobTol(VisionContext *vision, unsigned code,
                       unsigned tolerance_x_px, unsigned tolerance_y_px,
                       uint32_t now_ms);
int Vision_RequestObservation(VisionContext *vision,uint16_t session,uint16_t request,
    VisionObsMode mode,uint8_t color,uint8_t ring,uint8_t slot);
const VisionObservation *Vision_GetObservation(const VisionContext *vision,uint32_t now);
int Vision_EndObservation(VisionContext *vision);
int Vision_ReportProgress(VisionContext *vision,uint16_t session,uint8_t picks,uint8_t places,uint8_t done);
int Vision_CancelQr(VisionContext *vision);
int Vision_Cancel(VisionContext *vision);
int Vision_Reset(VisionContext *vision);
int Vision_QueryStatus(VisionContext *vision);
const VisionPosition *Vision_GetPosition(const VisionContext *vision,
                                         uint32_t now_ms);
uint8_t Vision_TakeQr(VisionContext *vision, char code[VISION_TASK_CODE_SIZE]);

void Vision_SetStop(VisionContext *vision, VisionStop stop, void *user);
int Vision_StartRingAlign(VisionContext *vision, uint8_t target,
                          uint32_t now_ms);
VisionRingState Vision_GetRingState(const VisionContext *vision);
uint8_t Vision_RingActive(const VisionContext *vision);
uint8_t Vision_RingSucceeded(const VisionContext *vision);
uint8_t Vision_RingFailed(const VisionContext *vision);
uint8_t Vision_RingTarget(const VisionContext *vision);
uint16_t Vision_RingSession(const VisionContext *vision);
uint16_t Vision_RingStep(const VisionContext *vision);
uint32_t Vision_RingStartedAt(const VisionContext *vision);
uint32_t Vision_RingStepStartedAt(const VisionContext *vision);
void Vision_RingMarkMoving(VisionContext *vision, uint32_t now_ms);
uint8_t Vision_RingMarkStepDone(VisionContext *vision, uint32_t now_ms);
uint8_t Vision_RingMarkStable(VisionContext *vision, uint32_t now_ms);
void Vision_RingClearPosition(VisionContext *vision);
void Vision_RingFail(VisionContext *vision, const char *reason);

/* Compatibility adapters used by the existing QR route. */
uint8_t RaceVision_Init(void);
uint8_t RaceVision_BeginScan(void);
uint8_t RaceVision_BeginScanSession(uint32_t session);
uint8_t RaceVision_AckQr(uint32_t session);
uint8_t RaceVision_ScanFailed(void);
uint8_t RaceVision_Poll(char code[VISION_TASK_CODE_SIZE]);
uint8_t RaceVision_Healthy(void);
void RaceVision_EndScan(void);
uint8_t RaceVision_ParseSeq(const char *line, char code[VISION_TASK_CODE_SIZE]);
void RaceVisionDecoder_Reset(RaceVisionDecoder *decoder);
uint8_t RaceVisionDecoder_Push(RaceVisionDecoder *decoder, uint8_t byte,
                               char code[VISION_TASK_CODE_SIZE]);

#endif
