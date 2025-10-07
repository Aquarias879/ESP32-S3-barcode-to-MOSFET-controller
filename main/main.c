/*
 * ESP32-S3 USB-HID barcode reader → 6 MOSFET channels
 * build & flash: idf.py erase_flash flash monitor
 * Partition table must include a SPIFFS partition labeled "spiffs"
 */

#include <stdio.h>
#include <stdbool.h>
#include <string.h>
#include <unistd.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/timers.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_spiffs.h"
#include "usb/usb_host.h"
#include "usb/hid_host.h"
#include "usb/hid_usage_keyboard.h"
#include "usb/hid_usage_mouse.h"
#include "driver/gpio.h"
#include "esp_system.h" 

/* ─────────── configuration ─────────────────────────────────────── */
#define MAX_CODES        6 // maximum number of barcodes depend on requirements should be 3,5,6 
#define CODE_MAX_LEN     64
#define TRIGGER_MS       10000   // 10 seconds for MOSFET ON
#define MOUNT_PATH       "/spiffs"
#define SPIFFS_LABEL     "storage"
#define BARCODE_FILE     MOUNT_PATH "/barcodes.txt"

static const uint8_t MOSFET_GPIO[MAX_CODES] = {2,4,5,6,7,8};//,8}; // {2,3,5,6,7,8}; all pin for mosfet 
static const uint8_t LED_GPIO   [MAX_CODES] = {9,10,11,12,13,14}; //,{9,10,11,12,13,14}; pin for led this already removed from pcb 
#define LED_A_GPIO      GPIO_NUM_21
//#define LED_B_GPIO      GPIO_NUM_38
#define APP_QUIT_PIN    GPIO_NUM_0

static const char *TAG = "BARCODE";

static bool   learn_mode = false;
static char   codes[MAX_CODES][CODE_MAX_LEN];
static size_t code_count = 0;
static TimerHandle_t timers[MAX_CODES];

static char   scan_buf[CODE_MAX_LEN];
static size_t scan_idx = 0;

static int  active_channel = -1;

/* ─────────── event queue ───────────────────────────────────────── */
typedef enum { APP_EVENT = 0, APP_EVENT_HID_HOST } app_event_group_t;
typedef struct {
    app_event_group_t event_group;
    struct {
        hid_host_device_handle_t handle;
        hid_host_driver_event_t  event;
        void                    *arg;
    } hid_host_device;
} app_event_queue_t;
static QueueHandle_t app_evt_q;

/* ─────────── ASCII table for boot keycodes ─────────────────────── */
static const uint8_t key2ascii[57][2] = {
{0,0},{0,0},{0,0},{0,0},{'a','A'},{'b','B'},{'c','C'},{'d','D'},{'e','E'},{'f','F'},
{'g','G'},{'h','H'},{'i','I'},{'j','J'},{'k','K'},{'l','L'},{'m','M'},{'n','N'},{'o','O'},
{'p','P'},{'q','Q'},{'r','R'},{'s','S'},{'t','T'},{'u','U'},{'v','V'},{'w','W'},{'x','X'},
{'y','Y'},{'z','Z'},{'1','!'},{'2','@'},{'3','#'},{'4','$'},{'5','%'},{'6','^'},{'7','&'},
{'8','*'},{'9','('},{'0',')'},{'\r','\r'},{0,0},{'\b',0},{0,0},{' ',' '},{'-','_'},{'=','+'},
{'[','{'},{']','}'},{'\\','|'},{'\\','|'},{';',':'},{'\'','"'},{'`','~'},{',','<'},{'.','>'},{'/','?'}
};
static inline bool is_shift(uint8_t m){ return m & (HID_LEFT_SHIFT|HID_RIGHT_SHIFT); }
static inline bool scancode2char(uint8_t mod,uint8_t code,unsigned char *c){
    if(code < HID_KEY_A || code > HID_KEY_SLASH) return false;
    *c = key2ascii[code][is_shift(mod)];
    return true;
}

/* ─────────── GPIO ──────────────────────────────────────────────── */
static void gpio_init(void){
    gpio_config_t cfg={.mode=GPIO_MODE_OUTPUT,.pull_up_en=0,.pull_down_en=0,.intr_type=0};
    uint64_t mask=0; for(int i=0;i<MAX_CODES;i++) mask|=1ULL<<MOSFET_GPIO[i];
    cfg.pin_bit_mask = mask; gpio_config(&cfg);
    for(int i=0;i<MAX_CODES;i++) gpio_set_level(MOSFET_GPIO[i],0);

    mask=0; for(int i=0;i<MAX_CODES;i++) mask|=1ULL<<LED_GPIO[i];
    cfg.pin_bit_mask = mask; gpio_config(&cfg);
    for(int i=0;i<MAX_CODES;i++) gpio_set_level(LED_GPIO[i],0);

    cfg.pin_bit_mask = (1ULL<<LED_A_GPIO); gpio_config(&cfg);
    gpio_set_level(LED_A_GPIO,1); 
}
typedef struct {
    gpio_num_t pin;
    int count;
    int delay;
    TimerHandle_t timer;
} blink_ctx_t;

static void blink_timer_cb(TimerHandle_t xTimer) {
    blink_ctx_t *ctx = (blink_ctx_t *) pvTimerGetTimerID(xTimer);
    static bool state = false;

    if (ctx->count > 0) {
        gpio_set_level(ctx->pin, state);
        state = !state;
        ctx->count--;
    } else {
        gpio_set_level(ctx->pin, 1); // ensure OFF
        xTimerStop(ctx->timer, 0);
    }
}

void blink_non_blocking(gpio_num_t pin, int n, int ms) {
    static blink_ctx_t ctx;
    ctx.pin = pin;
    ctx.count = n * 3;  // ON + OFF = 2 step
    ctx.delay = ms;

    if (ctx.timer == NULL) {
        ctx.timer = xTimerCreate("blinkTimer",
                                 pdMS_TO_TICKS(ms),
                                 pdTRUE, &ctx,
                                 blink_timer_cb);
    }
    xTimerStart(ctx.timer, 0);
}

static void reset_lock(void){
    for(int i = 0; i < MAX_CODES; i++) {
        gpio_set_level(MOSFET_GPIO[i], 0);
    }
    active_channel = -1; // optional: mark system idle
    gpio_set_level(LED_A_GPIO, 0);
    //blink_non_blocking(LED_A_GPIO, 1, 100); // indicate reset
}

/* ─────────── Text-file helpers ─────────────────────────────────── */
static esp_err_t load_codes(void)
{
    FILE *f = fopen(BARCODE_FILE,"r");
    if(!f){ code_count=0; return ESP_OK; }

    char line[CODE_MAX_LEN+4]; code_count=0;
    while(fgets(line,sizeof(line),f) && code_count<MAX_CODES){
        size_t len=strcspn(line,"\r\n"); line[len]='\0';
        if(len) strncpy(codes[code_count++],line,CODE_MAX_LEN);
    }
    fclose(f);
    ESP_LOGI(TAG,"loaded %d code(s)",(int)code_count);
    return ESP_OK;
}
static void save_codes(void)
{
    FILE *f=fopen(BARCODE_FILE,"w");
    if(!f){ ESP_LOGE(TAG,"save failed"); return; }
    for(size_t i=0;i<code_count;i++) fprintf(f,"%s\n",codes[i]);
    fclose(f);
}
static void clear_codes(void){ code_count=0; save_codes(); }
static bool add_code(const char *s){
    if(code_count>=MAX_CODES) return false;
    strncpy(codes[code_count++],s,CODE_MAX_LEN); save_codes(); return true;
}

static void timer_cb(TimerHandle_t h)
{
    int idx = (int) pvTimerGetTimerID(h);

    gpio_set_level(MOSFET_GPIO[idx], 0);   // OFF
    gpio_set_level(LED_GPIO[idx],    1);

    if (active_channel == idx)          // mark system idle again
        active_channel = -1;
}


/* ─────────── barcode processing ───────────────────────────────── */
static void handle_code(const char *s)
{
    ESP_LOGI(TAG,"Scan: %s",s);

    if(!strcmp(s,"SETTING")){
        learn_mode=true; 
        clear_codes(); 
        reset_lock();
        return;
    }
  
    if(learn_mode){
        if(add_code(s)){
            blink_non_blocking(LED_A_GPIO,1,100);
            if(code_count>=MAX_CODES){
                blink_non_blocking(LED_A_GPIO,5,100);
                learn_mode=false; 
                //gpio_set_level(LED_A_GPIO,1);
            }
        }
        return;
    }

    if (active_channel != -1) {
        ESP_LOGW(TAG, "channel %d still active – ignoring scan \"%s\"", active_channel, s);
        return;                                   // busy → do nothing
    }

    for (size_t i = 0; i < code_count; ++i) {
        if (!strcmp(s, codes[i])) {
            active_channel = (int) i;             // now busy
            gpio_set_level(MOSFET_GPIO[i], 1);    // ON
            xTimerStart(timers[i], 0);            // (re)start 5-s timer
            break;
        }
    }
}
/* ─────────── HID keyboard helpers ─────────────────────────────── */
static void hid_keyboard_event(uint8_t mod,uint8_t code,bool pressed)
{
    if(!pressed) return;
    unsigned char ch; if(!scancode2char(mod,code,&ch)) return;
    putchar(ch); if(ch=='\r') putchar('\n');

    if(ch=='\r'){
        if(scan_idx){
            scan_buf[scan_idx]='\0'; handle_code(scan_buf); scan_idx=0;
        }
    }else if(ch>=32 && ch<=126){
        if(scan_idx < CODE_MAX_LEN-1) scan_buf[scan_idx++] = ch;
    }
}
static void kbd_report_cb(const uint8_t *d,int l)
{
    if(l < sizeof(hid_keyboard_input_report_boot_t)) return;
    const hid_keyboard_input_report_boot_t *r=(const void*)d;
    static uint8_t prev[HID_KEYBOARD_KEY_MAX]={0};
    for(int i=0;i<HID_KEYBOARD_KEY_MAX;i++)
        if(r->key[i] && !memchr(prev,r->key[i],HID_KEYBOARD_KEY_MAX))
            hid_keyboard_event(r->modifier.val,r->key[i],true);
    memcpy(prev,r->key,HID_KEYBOARD_KEY_MAX);
}
static void mouse_report_cb  (const uint8_t *d,int l){}
static void generic_report_cb(const uint8_t *d,int l){}

/* ─────────── HID callbacks ────────────────────────────────────── */
void hid_host_interface_callback(hid_host_device_handle_t dev,
                                 hid_host_interface_event_t ev, void *arg)
{
    uint8_t buf[64]; size_t len; hid_host_dev_params_t p;
    hid_host_device_get_params(dev,&p);
    if(ev==HID_HOST_INTERFACE_EVENT_INPUT_REPORT){
        hid_host_device_get_raw_input_report_data(dev,buf,64,&len);
        if(p.sub_class==HID_SUBCLASS_BOOT_INTERFACE){
            if(p.proto==HID_PROTOCOL_KEYBOARD) kbd_report_cb(buf,len);
            else if(p.proto==HID_PROTOCOL_MOUSE) mouse_report_cb(buf,len);
        }else generic_report_cb(buf,len);
    }else if(ev==HID_HOST_INTERFACE_EVENT_DISCONNECTED){
        hid_host_device_close(dev);
    }
}
void hid_host_device_event(hid_host_device_handle_t dev,
                           hid_host_driver_event_t ev, void *arg)
{
    if(ev==HID_HOST_DRIVER_EVENT_CONNECTED){
        const hid_host_device_config_t cfg={.callback=hid_host_interface_callback};
        hid_host_device_open(dev,&cfg);
        hid_host_device_start(dev);
    }
}

void hid_host_device_callback(hid_host_device_handle_t dev,
                              hid_host_driver_event_t ev, void *arg)
{
    app_event_queue_t e={.event_group=APP_EVENT_HID_HOST,
                         .hid_host_device={.handle=dev,.event=ev,.arg=arg}};
    xQueueSend(app_evt_q,&e,0);
}

/* ─────────── USB-host housekeeping task ───────────────────────── */
static void usb_lib_task(void *arg)
{
    usb_host_config_t cfg={.skip_phy_setup=false,.intr_flags=ESP_INTR_FLAG_LEVEL1};
    usb_host_install(&cfg); xTaskNotifyGive(arg);
    while(true){
        uint32_t f; usb_host_lib_handle_events(portMAX_DELAY,&f);
        if(f & USB_HOST_LIB_EVENT_FLAGS_NO_CLIENTS){
            usb_host_device_free_all();break;
        }
    }
    vTaskDelay(10); usb_host_uninstall(); vTaskDelete(NULL);
}

/* ─────────── BOOT button ISR ──────────────────────────────────── */
static void btn_isr(void *arg){
    app_event_queue_t e={.event_group=APP_EVENT};
    xQueueSendFromISR(app_evt_q,&e,NULL);
}

/* ─────────── main ─────────────────────────────────────────────── */
void app_main(void)
{
    gpio_init();

    esp_vfs_spiffs_conf_t spiffs={
        .base_path = MOUNT_PATH,
        .partition_label = SPIFFS_LABEL,
        .max_files = 4,
        .format_if_mount_failed = true
    };
    esp_err_t res = esp_vfs_spiffs_register(&spiffs);
    bool spiffs_ok = (res == ESP_OK);
    if(!spiffs_ok && res != ESP_ERR_NOT_FOUND) ESP_ERROR_CHECK(res);
    if(spiffs_ok) ESP_ERROR_CHECK(load_codes());
    else          ESP_LOGW(TAG,"SPIFFS absent – list in RAM only!");

    for(int i=0;i<MAX_CODES;i++)
        timers[i]=xTimerCreate("tm",pdMS_TO_TICKS(TRIGGER_MS),pdFALSE,(void*)i,timer_cb);

    gpio_config_t in={.pin_bit_mask=BIT64(APP_QUIT_PIN),.mode=GPIO_MODE_INPUT,
                      .pull_up_en=1,.intr_type=GPIO_INTR_NEGEDGE};
    gpio_config(&in);
    gpio_install_isr_service(ESP_INTR_FLAG_LEVEL1);
    gpio_isr_handler_add(APP_QUIT_PIN,btn_isr,NULL);

    xTaskCreatePinnedToCore(usb_lib_task,"usb_events",4096,
                            xTaskGetCurrentTaskHandle(),2,NULL,0);
    ulTaskNotifyTake(false,1000);

    hid_host_driver_config_t hid_cfg={.create_background_task=true,.task_priority=5,
                                      .stack_size=4096,.callback=hid_host_device_callback};
    hid_host_install(&hid_cfg);

    app_evt_q=xQueueCreate(10,sizeof(app_event_queue_t));

    while(true){
        app_event_queue_t e;
        xQueueReceive(app_evt_q,&e,portMAX_DELAY);
        if(e.event_group==APP_EVENT){
            usb_host_lib_info_t info; usb_host_lib_info(&info);
            if(info.num_devices==0) break;
            ESP_LOGW(TAG,"remove USB devices then press BOOT again");
        }else{
            hid_host_device_event(e.hid_host_device.handle,
                                  e.hid_host_device.event,
                                  e.hid_host_device.arg);
        }
    }

    hid_host_uninstall();
    gpio_isr_handler_remove(APP_QUIT_PIN);
    vQueueDelete(app_evt_q);
    if(spiffs_ok) esp_vfs_spiffs_unregister(SPIFFS_LABEL);
}
