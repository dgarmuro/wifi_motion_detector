#include <stdio.h>
#include <math.h>
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "nvs_flash.h"

#include "freertos/queue.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/portmacro.h"

#define ESP_WIFI_SSID CONFIG_ESP_WIFI_SSID
#define ESP_WIFI_PASSWORD CONFIG_ESP_WIFI_PASSWORD

#define WINDOW_SIZE 100
#define THRESHOLD 10
#define NUM_SUBCARRIERS 64
#define NUM_SUBCARRIERS_CLEAN 20
#define CALIBRATION_PACKETS 10
#define NBVI_THRESHOLD 0.01


static float baseline_amplitudes[NUM_SUBCARRIERS][CALIBRATION_PACKETS];
static float nbvi[NUM_SUBCARRIERS] = {0.0};
static int clean_subportadoras[NUM_SUBCARRIERS_CLEAN] = {0}; // Índices de las mejores subportadoras

static bool calibration_done = false;
static int calibration_count = 0;
static int clean_idx = 0;
static bool wifi_connected = false;
static int valid_samples = 0;

static QueueHandle_t cola_amplitudes = NULL;


typedef struct {
    int index;
    float nbvi;
} SubcarrierInfo;

typedef struct {
    float varianza;
    float media;
} MediaVarianza;

typedef struct {
    float amplitud;
    int subport_idx;
} ColaElements;

/*****************************
FUNCIONES AUXILIARES
*****************************/

// Compara NBVI para filtrar subcarriers
static int compare_nbvi(const void *a, const void * b)
{
    float nbvi_a = ((SubcarrierInfo *)a)->nbvi;
    float nbvi_b = ((SubcarrierInfo *)b)->nbvi;
    return (nbvi_a < nbvi_b) - (nbvi_a > nbvi_b);
}

// Compara floats para ordenar de menor a mayor
static int order_asc(const void *a, const void *b)
{
    float fa = *(const float *)a;
    float fb = *(const float *)b;

    if (fa < fb) return -1;
    if (fa > fb) return 1;
    return 0;
}

// Calcula varianza y media
MediaVarianza variance_compute(float *amplitudes, int n_elemns )
{
    // Calcular media
    float media_j = 0.0;
    for (int k = 0; k < n_elemns; k++)
    {
        media_j += amplitudes[k];
    }
    media_j /= n_elemns;

    // Calcular varianza
    float varianza_j = 0.0;
    for (int k = 0; k < n_elemns; k++)
    {
        float diff = amplitudes[k] - media_j;
        varianza_j += diff * diff;
    }

    MediaVarianza mv;
    mv.varianza = varianza_j;
    mv.media = media_j;
    return mv;
}

// Mide desviación típica en el CSI promedio
float compute_variation(float * csi_window)
{
    if (!calibration_done || (valid_samples < WINDOW_SIZE)) return -99;

    MediaVarianza mv = variance_compute(csi_window, WINDOW_SIZE);

    return sqrtf(mv.varianza / WINDOW_SIZE); 
}

void amplitud_compute(wifi_csi_info_t *info, int *clean_subportadoras)
{
    // Amplitudes
    int8_t *buf = info->buf;
    int len = info -> len;
    
    int sub_idx = 0;
    int clean_idx_sub = 0;
    if (len < 128) {
        ESP_LOGW("CSI", "Paquete CSI incompleto: len=%d", len);
        return;
    }
    ESP_LOGI("CSI", "Paquete recibido: RSSI=%d, len=%d",info->rx_ctrl.rssi, info->len);
    for (int i = 0; i < len && sub_idx < NUM_SUBCARRIERS; i += 2) {
        //ESP_LOGI("CSI", "Paquete recibido: RSSI=%d, len=%d, subcarriers procesadas=%d",info->rx_ctrl.rssi, info->len, sub_idx);
        int8_t I = buf[i];
        int8_t Q = buf[i + 1];
        float amplitud_i = 0;
        if (calibration_done) {
            ESP_LOGI("TEST", "sub_idx %d, clean_idx_sub: %d, clean_subportadoras: %d", sub_idx, clean_idx_sub,clean_subportadoras[clean_idx_sub] );
        }
        if (clean_subportadoras && sub_idx == clean_subportadoras[clean_idx_sub]){
            amplitud_i = sqrtf((float)I * I + (float)Q * Q); // Esto se envía a la cola
            ColaElements e;
            e.amplitud = amplitud_i;
            e.subport_idx = sub_idx;
            ESP_LOGI("DETECT", "Enviada amplitud %f, sub idx: %d", e.amplitud, e.subport_idx);
            xQueueSend(cola_amplitudes, &e,0);
            clean_idx_sub ++;
        }
        else if(!calibration_done) {
            amplitud_i = sqrtf((float)I * I + (float)Q * Q); // Esto se envía a la cola
            ColaElements e;
            e.amplitud = amplitud_i;
            e.subport_idx = sub_idx;
            ESP_LOGI("CAL", "Enviada amplitud %f, sub idx: %d", e.amplitud, e.subport_idx);
            xQueueSend(cola_amplitudes, &e,0);
        }
        sub_idx++;
        
    }
}

// Lee cola de amplitudes para calibrar
void calibracion(void *arg)
{
    ESP_LOGI("CAL", "Calibración iniciada");
    int calibration_count[NUM_SUBCARRIERS] = {0};
    int packages_count = 0;
    do{
        ColaElements e;
        if (xQueueReceive(cola_amplitudes, &e, portMAX_DELAY) == pdTRUE) {
            baseline_amplitudes[e.subport_idx][calibration_count[e.subport_idx]] = e.amplitud;
            ESP_LOGW("CAL", "Recibida amplitud %f, sub idx: %d, recuento: %d", e.amplitud, e.subport_idx, packages_count);
            calibration_count[e.subport_idx] ++;
            packages_count ++;
        }else{
            ESP_LOGE("ERR", "ERROR AL RECIBIR MENSAJE POR COLA AL CALIBRAR");
        }

    } while (packages_count < CALIBRATION_PACKETS * NUM_SUBCARRIERS);


    SubcarrierInfo subportadora_info[NUM_SUBCARRIERS];
    for (int j = 0; j < NUM_SUBCARRIERS; j++)
    {
        MediaVarianza mv = variance_compute(baseline_amplitudes[j], WINDOW_SIZE);
        float varianza_j = mv.varianza;
        float media_j = mv.media;
        varianza_j /= (CALIBRATION_PACKETS - 1);

        // NBVI = varianza normalizada por media^2
        nbvi[j] = (media_j > 0) ? varianza_j / (media_j * media_j) : 0;

        subportadora_info[j].index = j;
        subportadora_info[j].nbvi = nbvi[j];
    }

    // Ordenar de más bajo a mas alto
    qsort(subportadora_info, NUM_SUBCARRIERS, sizeof(SubcarrierInfo), order_asc);

    // Seleccionar X mejores
    clean_idx = 0;
    for (int j = 0; j < NUM_SUBCARRIERS && clean_idx < NUM_SUBCARRIERS_CLEAN; j++)
    {
        if (subportadora_info[j].nbvi < NBVI_THRESHOLD)
        {
            clean_subportadoras[clean_idx++] = subportadora_info[j].index;  
        } 
    }
    qsort(clean_subportadoras, clean_idx, sizeof(float), compare_nbvi);
    calibration_done = true;
    ESP_LOGI("NBVI", "Calibración completa. %d subportadoras seleccionadas.", clean_idx);
    vTaskDelete(NULL);
}

// Lee cola para detección de movimiento
void deteccion(void *arg)
{
    int contador = 0;
    float sum_good = 0.0;
    float amplitudes[NUM_SUBCARRIERS_CLEAN] = {0.0};
    float csi_window[WINDOW_SIZE] = {0};
    int csi_index = 0;
    do{

        ColaElements e;
        
        if (xQueueReceive(cola_amplitudes, &e, portMAX_DELAY) == pdTRUE) {
            amplitudes[e.subport_idx] += e.amplitud;
            contador ++;
        }

        if (contador == clean_idx * WINDOW_SIZE) {
            contador = 0;

            for (int j = 0; j < clean_idx; j++) {
                sum_good += amplitudes[clean_subportadoras[j]];
            }
            float avg_good = (clean_idx > 0) ? sum_good / clean_idx : 0;

            csi_window[csi_index] = avg_good;

            if (csi_index == WINDOW_SIZE)
            {
                float variacion = compute_variation(csi_window);
                
                if (variacion == -99) continue;
                
                printf("%.2f - %d\n", variacion, THRESHOLD);

                if (variacion > THRESHOLD) {
                    printf("MOVIMIENTO\n");
                } else {
                    printf("QUIETO\n");
                }
            }

            csi_index = (csi_index + 1) % WINDOW_SIZE;
            if (valid_samples < WINDOW_SIZE) valid_samples++;
            ESP_LOGI("NEW VAL", "NEW VAL AVG: %f, idx: %d, clean idx: %d", avg_good, valid_samples, clean_idx);

           memset(amplitudes, 0.0, sizeof(amplitudes));

        }
    } while (1);

    
}


/*****************************
GESTOR DE EVENTOS
*****************************/

// Eventos para detectar si se ha conectado al WIFI
static void wifi_event_handler(void* arg,  esp_event_base_t event_base, int32_t event_id, void* event_data)
{
    if (event_base == WIFI_EVENT) {
        switch (event_id) {
            case WIFI_EVENT_STA_START:
                ESP_LOGI("WIFI", "STA START");
                break;

            case WIFI_EVENT_STA_CONNECTED:
                ESP_LOGI("WIFI", "Conectado al AP");
                wifi_connected = true;
                break;

            case WIFI_EVENT_STA_DISCONNECTED:
                ESP_LOGW("WIFI", "Desconectado del AP");
                break;
        }
    }

    if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t* event = (ip_event_got_ip_t*) event_data;
        ESP_LOGI("WIFI", "IP obtenida: " IPSTR, IP2STR(&event->ip_info.ip));
    }
}

/*****************************
FUNCIONES PRINCIPALES
*****************************/

// Callback que se ejecuta cada vez que se recibe un paquete CSI
// Calibra y tras calibrar encola amplitudes

void csi_callback(void *ctx, wifi_csi_info_t *info)
{
    if (!info || !info -> buf)
    {
        ESP_LOGE("CALLBACK", "Error callback, no hay info");
        return;
    }

    // Calibrar durante 10 seg aprox que equivale a recibir CALIBRATION_PACKETS
    
    if (!calibration_done && calibration_count < CALIBRATION_PACKETS)
    {
        ESP_LOGI("CAL","Encolando amplitudes... %d",calibration_count);
        amplitud_compute(info,NULL); // Encola amplitudes
    }

    // Calibración realizada: detección
    if (calibration_done)
    {
        // RESET COLA
        // Amplitudes de las subportadoras elegidas se mandan a la cola
        ESP_LOGI("DEC","Encolando amplitudes...");
        amplitud_compute(info,clean_subportadoras);
    }

    return;
}

void csi_task(void *arg)
{
    while (!wifi_connected) {
        vTaskDelay(pdMS_TO_TICKS(100));
    }

    ESP_LOGI("CSI", "Activando CSI desde tarea");

    ESP_ERROR_CHECK(esp_wifi_set_promiscuous(true));

    wifi_csi_config_t csi_config = {
        .lltf_en = true,
        .htltf_en = true,
        .stbc_htltf2_en = true,
        .ltf_merge_en = true,
        .channel_filter_en = false,
        .manu_scale = false,
        .shift = false
    };

    ESP_ERROR_CHECK(esp_wifi_set_csi_config(&csi_config));
    ESP_ERROR_CHECK(esp_wifi_set_csi_rx_cb(csi_callback, NULL));
    ESP_ERROR_CHECK(esp_wifi_set_csi(true));

    ESP_LOGI("CSI", "CSI activado correctamente");

    vTaskDelete(NULL);
}

void app_main(void)
{
    cola_amplitudes = xQueueCreate(200, sizeof(ColaElements));
    

    if (cola_amplitudes == NULL) {
        ESP_LOGE("QUEUE", "Error creando cola de amplitudes");
    }
    
    xTaskCreate(calibracion, "calibracion_task", 4096, NULL, 5, NULL);


    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
      ESP_ERROR_CHECK(nvs_flash_erase());
      ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    
    // Registran las funciones y es el sistema quien luego aplica lo que indican las funciones en base al evento
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL));

    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL));
    xTaskCreate(csi_task, "csi_task", 4096, NULL, 5, NULL);

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_LOGI("WIFI", "Inicializando WiFi");
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_LOGI("WIFI", "Modo STA configurado");
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));

    wifi_config_t sta_cfg = {
        .sta = {
            .ssid = ESP_WIFI_SSID,
            .password = ESP_WIFI_PASSWORD,
        },
    };
    ESP_LOGI("WIFI", "Configurando SSID: %s", ESP_WIFI_SSID);
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &sta_cfg));
    ESP_LOGI("WIFI", "Arrancando WiFi");
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_LOGI("WIFI", "Conectando a AP...");
    ESP_ERROR_CHECK(esp_wifi_connect());
    ESP_LOGI("WIFI", "Esperando...");

    //xTaskCreate(deteccion, "deteccion_task", 4096, NULL, 5, NULL);

    
}



/*
void csi_callback(void *ctx, wifi_csi_info_t *info)
{
    if (!info || !info -> buf)
    {
        ESP_LOGE("CALLBACK", "Error callback, no hay info");
        return;
    }

    // Filtrar por MAC
    uint8_t router_mac[6] = {0x2c, 0x96, 0x82, 0xf5, 0x84, 0x62};
    //printf("MAC: %02x:%02x:%02x:%02x:%02x:%02x  RSSI: %d  len: %d\n",info->mac[0], info->mac[1], info->mac[2],info->mac[3], info->mac[4], info->mac[5],info->rx_ctrl.rssi, info->len);
    //printf("\n");
    

    // Amplitudes
    int8_t *buf = info->buf;
    int len = info -> len;
    
    float amplitudes[NUM_SUBCARRIERS];
    int sub_idx = 0;

    if (len < 128) {
        ESP_LOGW("CSI", "Paquete CSI incompleto: len=%d", len);
        return;
    }
    ESP_LOGI("CSI", "Paquete recibido: RSSI=%d, len=%d",info->rx_ctrl.rssi, info->len);
    for (int i = 0; i < len && sub_idx < NUM_SUBCARRIERS; i += 2) {
        int8_t I = buf[i];
        int8_t Q = buf[i + 1];
        //ESP_LOGI("CSI", "Paquete recibido: RSSI=%d, len=%d, subcarriers procesadas=%d",info->rx_ctrl.rssi, info->len, sub_idx);

        amplitudes[sub_idx] = sqrtf((float)I * I + (float)Q * Q);
        sub_idx++;
    }
    

    // Calibrar durante 10 seg aprox que equivale a recibir CALIBRATION_PACKETS
    
    if (!calibration_done && calibration_count < CALIBRATION_PACKETS)
    {
        printf("Calibrando... %d\n",calibration_count);
        for (int j = 0; j < NUM_SUBCARRIERS; j++) {
            baseline_amplitudes[j][calibration_count] = amplitudes[j];
        }
        calibration_count++;

        if (calibration_count == CALIBRATION_PACKETS) // Se reciben todos los paquetes, se calcula desviación
        {
            printf("Calibración completada\n");
            SubcarrierInfo subportadora_info[NUM_SUBCARRIERS];
            for (int j = 0; j < NUM_SUBCARRIERS; j++)
            {
                // Calcular media
                float media_j = 0.0;
                for (int k = 0; k < CALIBRATION_PACKETS; k++)
                {
                    media_j += baseline_amplitudes[j][k];
                }
                media_j /= CALIBRATION_PACKETS;

                // Calcular varianza
                float varianza_j = 0.0;
                for (int k = 0; k < CALIBRATION_PACKETS; k++)
                {
                    float diff = baseline_amplitudes[j][k] - media_j;
                    varianza_j += diff * diff;
                }
                varianza_j /= (CALIBRATION_PACKETS - 1);

                // NBVI = varianza normalizada por media^2
                nbvi[j] = (media_j > 0) ? varianza_j / (media_j * media_j) : 0;

                subportadora_info[j].index = j;
                subportadora_info[j].nbvi = nbvi[j];
            }

            // Ordenar de más bajo a mas alto
            qsort(subportadora_info, NUM_SUBCARRIERS, sizeof(SubcarrierInfo), compare_nbvi);

            // Seleccionar X mejores
            clean_idx = 0;
            for (int j = 0; j < NUM_SUBCARRIERS && clean_idx < NUM_SUBCARRIERS_CLEAN; j++)
            {
                if (subportadora_info[j].nbvi < NBVI_THRESHOLD)
                {
                    clean_subportadoras[clean_idx++] = subportadora_info[j].index;  
                } 
            }
            calibration_done = true;
            ESP_LOGI("NBVI", "Calibración completa. %d subportadoras seleccionadas.", clean_idx);
            
        }
        return;

    }*/