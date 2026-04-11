#include <stdio.h>
#include <math.h>
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "nvs_flash.h"

#define ESP_WIFI_SSID CONFIG_ESP_WIFI_SSID
#define ESP_WIFI_PASSWORD CONFIG_ESP_WIFI_PASSWORD

#define WINDOW_SIZE 100
#define THRESHOLD 10
#define NUM_SUBCARRIERS 64
#define NUM_SUBCARRIERS_CLEAN 20
#define CALIBRATION_PACKETS 10
#define NBVI_THRESHOLD 0.01

static float csi_window[WINDOW_SIZE] = {0};
static float baseline_amplitudes[NUM_SUBCARRIERS][CALIBRATION_PACKETS];
static float nbvi[NUM_SUBCARRIERS] = {0.0};
static int clean_subportadoras[NUM_SUBCARRIERS_CLEAN] = {0}; // Índices de las mejores subportadoras
static int csi_index = 0;
static bool calibration_done = false;
static int calibration_count = 0;
static int clean_idx = 0;
static bool wifi_connected = false;
static int valid_samples = 0;


typedef struct {
    int index;
    float nbvi;
} SubcarrierInfo;


static int compare_nbvi(const void *a, const void * b)
{
    float nbvi_a = ((SubcarrierInfo *)a)->nbvi;
    float nbvi_b = ((SubcarrierInfo *)b)->nbvi;
    return (nbvi_a < nbvi_b) - (nbvi_a > nbvi_b);
}

void csi_callback(void *ctx, wifi_csi_info_t *info)
{
    if (!info || !info -> buf)
    {
        ESP_LOGE("CALLBACK", "Error callback, no hay info");
        return;
    }

   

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

    }

    // Calibración realizada: detección
    if (calibration_done)
    {
        float sum_good = 0;
        for (int j = 0; j < clean_idx; j++) {
            sum_good += amplitudes[clean_subportadoras[j]];
        }
        float avg_good = (clean_idx > 0) ? sum_good / clean_idx : 0;

        csi_window[csi_index] = avg_good;
        csi_index = (csi_index + 1) % WINDOW_SIZE;
        if (valid_samples < WINDOW_SIZE) valid_samples++;
        ESP_LOGI("NEW VAL", "NEW VAL AVG: %f, idx: %d, clean idx: %d", avg_good, valid_samples, clean_idx);

        for (int i = 0; i < 5; i++) { 
            printf("%.2f ", amplitudes[i]);
        }
        printf("\n");
    }

    printf("\n");
}

// Mide desviación típica en el CSI promedio
float compute_variation(void)
{
    if (!calibration_done || (valid_samples < WINDOW_SIZE)) return -99;

    float mean = 0;

    for (int i = 0; i < WINDOW_SIZE; i++) {
        ESP_LOGW("CSI WINDOW", "%f", csi_window[i]);
        mean += csi_window[i];
    }
    mean /= WINDOW_SIZE;
    printf("MEAN: %f\n", mean);

    float var = 0;
    for (int i = 0; i < WINDOW_SIZE; i++) {
        float diff = csi_window[i] - mean;
        printf("DIFF: %f - %f = %f\n",csi_window[i],mean, diff);
        var += diff * diff;
    }

    return sqrtf(var / WINDOW_SIZE); 
}

// Task que periodicamente mide la variacion
void compute_variation_task(void *arg)
{
    while(1)
    {
        vTaskDelay(pdMS_TO_TICKS(500));
        float variacion = compute_variation();

        if (variacion == -99)
        {
            continue;
        }

        printf("%.2f - %d\n", variacion, THRESHOLD);

        if (variacion > THRESHOLD) {
            printf("MOVIMIENTO\n");
        } else {
            printf("QUIETO\n");
        }
    }
}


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

void app_main_v2(void)
{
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

    xTaskCreate(compute_variation_task, "compute_task", 4096, NULL, 5, NULL);
    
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