#include <arduino.h>
#include <driver/gptimer.h>

// Control loop task handle
// Control loop frequency
constexpr int CONTROL_LOOP_FREQ_HZ = 500; // Hz
// Resolution of the control loop timer
constexpr int TIMER_RESOLUTION = 1'000'000; // 1Mhz, 1 us
// [][] calculated values below, do not edit manually
constexpr int TIMER_ALARM_COUNT = TIMER_RESOLUTION / CONTROL_LOOP_FREQ_HZ;
constexpr float CONTROL_LOOP_DT_S = 1.0f / CONTROL_LOOP_FREQ_HZ;

static bool IRAM_ATTR timer_on_alarm_cb(gptimer_handle_t timer, const gptimer_alarm_event_data_t *edata, void *user_ctx)
{
    BaseType_t high_task_awoken = pdFALSE;
    vTaskNotifyGiveFromISR(timer_task_handle, &high_task_awoken);
    return (high_task_awoken == pdTRUE); // return true if a higher priority task was awoken
}

// Configure the timer
gptimer_config_t timer_config = {
    .clk_src = GPTIMER_CLK_SRC_DEFAULT,
    .direction = GPTIMER_COUNT_UP,
    .resolution_hz = TIMER_RESOLUTION,
    .intr_priority = 0, // Let driver choose a low priority
    .flags = {
        .intr_shared = false, // Don't share the interrupt
        .allow_pd = false, // Don't allow power down
    },
};
if (esp_err_t err = gptimer_new_timer(&timer_config, &timer); err != ESP_OK)
{
    LOG_ERROR(TAG, "gptimer_new_timer failed");
    return Status::Failure;
}


gptimer_event_callbacks_t cbs = {
    .on_alarm = timer_on_alarm_cb, // link the alarm callback
};
if (esp_err_t err = gptimer_register_event_callbacks(timer, &cbs, NULL); err != ESP_OK)
{
    LOG_ERROR(TAG, "gptimer_register_event_callbacks failed");
    return Status::Failure;
}


gptimer_alarm_config_t alarm_config = {
    .alarm_count = TIMER_ALARM_COUNT,
    .reload_count = 0,
    .flags = {
        .auto_reload_on_alarm = true,
    },
};
if (esp_err_t err = gptimer_set_alarm_action(timer, &alarm_config); err != ESP_OK)
{
    LOG_ERROR(TAG, "gptimer_set_alarm_action failed");
    return Status::Failure;
}


// Enable the timer
if (esp_err_t err = gptimer_enable(timer); err != ESP_OK)
{
    LOG_ERROR(TAG, "gptimer_enable failed");
    return Status::Failure;
}

Status ControlLoop::start()
{
    if (Status err = create_internal_task(); err != Status::Ok)
    {
        return err;
    }
    running = true; // allow the control loop task to run


    if (esp_err_t err = gptimer_start(timer); err != ESP_OK)
    {
        LOG_ERROR(TAG, "Error starting Control Loop timer : 0x%0X", err);
        return Status::Failure;
    }


    return Status::Ok;
}

Status ControlLoop::create_internal_task()
{
    // Create the control loop task ON REFLEX CORE
    BaseType_t err = xTaskCreatePinnedToCore([](void* PvParams){
        ControlLoop* control_loop = static_cast<ControlLoop*>(PvParams);
        running = true;
        
        // Main loop
        while (running)
        {
            // wait for timer interrupt notification
            ulTaskNotifyTake(pdTRUE, portMAX_DELAY);


            control_loop->control_task();
        }


        // clean up and delete task
        running = false;
        if (timer_task_handle != nullptr)
        {
            vTaskDelete(nullptr);
            timer_task_handle = nullptr;
        }
    },  "timer_task", 8192, this, configMAX_PRIORITIES - 1, &timer_task_handle, CORE_REFLEX);
}

    if (perf_counter++ == CONTROL_LOOP_FREQ_HZ)
    {
        // float ms_global = perf_global.get_avg_ms();
        // float ms_reader = perf_reader.get_avg_ms();
        // float ms_imu = perf_imu.get_avg_ms();
        // float ms_estimation = perf_estimation.get_avg_ms();
        // float ms_gait = perf_gait.get_avg_ms();
        // float ms_ik = perf_ik.get_avg_ms();
        // float ms_command = perf_command.get_avg_ms();
        // float ms_driver = perf_driver.get_avg_ms();


        // LOG_DEBUG(TAG, "Control loop perfs:");
        // LOG_DEBUG(TAG, "| Global | Reader |  IMU   | Estim  |  Gait  |   IK   |Command | Driver |");
        // LOG_DEBUG(TAG, "|--------|--------|--------|--------|--------|--------|--------|--------|");
        // LOG_DEBUG(TAG, "| %5.2f  | %5.2f  | %5.2f  | %5.2f  | %5.2f  | %5.2f  | %5.2f  | %5.2f  |", ms_global, ms_reader, ms_imu, ms_estimation, ms_gait, ms_ik, ms_command, ms_driver);
        perf_counter = 0;
        perf_global.reset();
        perf_reader.reset();
        perf_imu.reset();
        perf_estimation.reset();
        perf_gait.reset();
        perf_ik.reset();
        perf_command.reset();
        perf_driver.reset();
    }
