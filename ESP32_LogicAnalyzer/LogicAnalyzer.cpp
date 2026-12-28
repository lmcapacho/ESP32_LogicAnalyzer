#include "LogicAnalyzer.h"
#include "hal/capture_backend_bridge.h"
#include "hal/capture_backend.h"
#if defined(CONFIG_IDF_TARGET_ESP32S3)
#include "hal/esp32s3/capture_backend_esp32s3.h"
#include "driver/ledc.h"
#endif
#if !defined(CONFIG_IDF_TARGET_ESP32S3)
#include "hal/esp_soc_compat.h"
#endif

#if defined(CONFIG_IDF_TARGET_ESP32S3) && defined(LOGIC_ANALYZER_S3_TEST_SIGNAL)
namespace {
constexpr uint8_t kS3TestSignalPin = 47;
constexpr uint32_t kS3TestSignalHz = 1000;

void start_s3_test_signal()
{
    ledc_timer_config_t timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .timer_num = LEDC_TIMER_1,
        .freq_hz = kS3TestSignalHz,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer));

    ledc_channel_config_t channel = {
        .gpio_num = kS3TestSignalPin,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_1,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = LEDC_TIMER_1,
        .duty = 512,
        .hpoint = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&channel));
}
} // namespace
#endif

esp_err_t LogicAnalyzer::hal_esp32_dma_desc_init_bridge(void *ctx, int raw_byte_size)
{
    return static_cast<LogicAnalyzer *>(ctx)->esp32_dma_desc_init(raw_byte_size);
}

void LogicAnalyzer::hal_esp32_parallel_setup_bridge(void *ctx, const capture_config_t *cfg)
{
    static_cast<LogicAnalyzer *>(ctx)->esp32_parallel_setup(cfg);
}

void LogicAnalyzer::hal_esp32_start_capture_bridge(void *ctx)
{
    static_cast<LogicAnalyzer *>(ctx)->esp32_start_dma_capture();
}

void LogicAnalyzer::begin()
{
    capture_backend::Hooks backend_hooks = {};
#if !defined(CONFIG_IDF_TARGET_ESP32S3)
    backend_hooks.allocate_state = &LogicAnalyzer::hal_esp32_dma_desc_init_bridge;
    backend_hooks.configure_bus = &LogicAnalyzer::hal_esp32_parallel_setup_bridge;
    backend_hooks.arm_capture = &LogicAnalyzer::hal_esp32_start_capture_bridge;
#endif

    capture_config_t cfg;
#ifdef _DEBUG_MODE_
    Serial_Debug_Port.begin(Serial_Debug_Port_Baud);
// Using for development
// OLS_Port.begin(OLS_Port_Baud, SERIAL_8N1, 13, 12);
#endif

    OLS_Port.begin(OLS_Port_Baud);

#if defined(CONFIG_IDF_TARGET_ESP32S3) && defined(LOGIC_ANALYZER_S3_TEST_SIGNAL)
    start_s3_test_signal();
#endif

    // WiFi.mode(WIFI_OFF);
    // btStop();

    pinMode(LED_PIN, OUTPUT);

    // GPIO01 used for UART 0 RX, able to use it if you select different UART port (1,2) as OLS_Port
    // GPIO03 used for UART 0 TX
    // GPIO06 used for SCK, bootloop, //GPIO16 is UART2 RX
    // GPIO07 used for SDO, bootloop  //GPIO17 is UART2 TX
    // GPIO8 used for SDI, bootloop
    // GPIO9 lead SW_CPU_RESET on WROOVER module
    // GPI10 lead SW_CPU_RESET on WROOVER module
    // GPIO11 used for CMD, bootloop

    cfg.gpio_bus[0] = CH0_PIN;
    cfg.gpio_bus[1] = CH1_PIN;
    cfg.gpio_bus[2] = CH2_PIN;
    cfg.gpio_bus[3] = CH3_PIN;
    cfg.gpio_bus[4] = CH4_PIN;
    cfg.gpio_bus[5] = CH5_PIN;
    cfg.gpio_bus[6] = CH6_PIN;
    cfg.gpio_bus[7] = CH7_PIN;

    cfg.gpio_bus[8] = CH8_PIN;
    cfg.gpio_bus[9] = CH9_PIN;
    cfg.gpio_bus[10] = CH10_PIN;
    cfg.gpio_bus[11] = CH11_PIN;
    cfg.gpio_bus[12] = CH12_PIN;
    cfg.gpio_bus[13] = CH13_PIN;
    cfg.gpio_bus[14] = CH14_PIN;
    cfg.gpio_bus[15] = CH15_PIN;
    cfg.gpio_clk_out = CLK_OUT;
    cfg.gpio_clk_in = CLK_OUT;

    // GPIO 20,24,28,29,30,31 results bootloop

    cfg.bits = CAPTURE_BUS_BITS_16;
    cfg.clkspeed_hz = 2 * 1000 * 1000; // resulting pixel clock = 1MHz
    cfg.buf = &bufdesc;

    // enable_out_clock(I2S_HZ);
    // fill_dma_desc( bufdesc );
    capture_backend::InitConfig backend_cfg = {};
    backend_cfg.ctx = this;
    backend_cfg.gpio_clk_in = cfg.gpio_clk_in;
    backend_cfg.bits = CAPTURE_BUS_BITS_16;
    backend_cfg.parallel = &cfg;
    backend_cfg.raw_byte_size = CAPTURE_SIZE;
#if defined(CONFIG_IDF_TARGET_ESP32S3)
    backend_cfg.hooks = nullptr;
#else
    backend_cfg.hooks = &backend_hooks;
#endif
    if (!capture_backend::init(backend_cfg))
    {
        capture_backend_ready = false;
        return;
    }

}

void LogicAnalyzer::handleCommand(int cmdByte)
{
#ifdef _DEBUG_MODE_
    Serial_Debug_Port.printf("CMD: 0x%02X\r\n", cmdByte);
#endif

    int chan_num = 0;
    byte cmdBytes[4];

    switch (cmdByte)
    {
    case SUMP_RESET:
        break;
    case SUMP_QUERY:
        OLS_Port.print(F("1ALS"));
        // OLS_Port.print(F("1SLO"));
        break;
    case SUMP_ARM:
        if (!capture_backend_ready)
            break;
        captureMilli();
        break;
    case SUMP_TRIGGER_MASK_CH_A:
        getCmd(cmdBytes);
        trigger = ((uint16_t)cmdBytes[1] << 8) | cmdBytes[0];
#ifdef _DEBUG_MODE_
        if (trigger)
        {
            Serial_Debug_Port.printf("Trigger Set for inputs : ");
            for (int i = 0; i < 16; i++)
                if ((trigger >> i) & 0x1)
                    Serial_Debug_Port.printf("%d,  ", i);
            Serial_Debug_Port.println();
        }
#endif
        break;
    case SUMP_TRIGGER_VALUES_CH_A:
        getCmd(cmdBytes);

        trigger_values = ((uint16_t)cmdBytes[1] << 8) | cmdBytes[0];
#ifdef _DEBUG_MODE_
        if (trigger)
        {
            Serial_Debug_Port.printf("Trigger Val for inputs : ");
            for (int i = 0; i < 16; i++)
                if ((trigger >> i) & 0x1)
                    Serial_Debug_Port.printf("%C,  ", ((trigger_values >> i) & 0x1 ? 'H' : 'L'));
            Serial_Debug_Port.println();
        }
#endif
        break;

    case SUMP_TRIGGER_MASK_CH_B:
    case SUMP_TRIGGER_MASK_CH_C:
    case SUMP_TRIGGER_MASK_CH_D:
    case SUMP_TRIGGER_VALUES_CH_B:
    case SUMP_TRIGGER_VALUES_CH_C:
    case SUMP_TRIGGER_VALUES_CH_D:
    case SUMP_TRIGGER_CONFIG_CH_A:
    case SUMP_TRIGGER_CONFIG_CH_B:
    case SUMP_TRIGGER_CONFIG_CH_C:
    case SUMP_TRIGGER_CONFIG_CH_D:
        getCmd(cmdBytes);
        /*
            No config support
        */
        break;
    case SUMP_SET_DIVIDER:
        /*
              the shifting needs to be done on the 32bit unsigned long variable
            so that << 16 doesn't end up as zero.
        */
        getCmd(cmdBytes);
        divider = cmdBytes[2];
        divider = divider << 8;
        divider += cmdBytes[1];
        divider = divider << 8;
        divider += cmdBytes[0];
#if defined(CONFIG_IDF_TARGET_ESP32S3)
        capture_backend::set_sample_rate(100000000UL / (divider + 1UL));
#else
        setupDelay();
#endif
        break;
    case SUMP_SET_READ_DELAY_COUNT:
        getCmd(cmdBytes);
        readCount = 4 * (((cmdBytes[1] << 8) | cmdBytes[0]) + 1);
        if (readCount > MAX_CAPTURE_SIZE)
            readCount = MAX_CAPTURE_SIZE;
        delayCount = 4 * (((cmdBytes[3] << 8) | cmdBytes[2]) + 1);
        if (delayCount > MAX_CAPTURE_SIZE)
            delayCount = MAX_CAPTURE_SIZE;
        break;

    case SUMP_SET_FLAGS:
        getCmd(cmdBytes);
        rleEnabled = cmdBytes[1] & 0x1;
        channels_to_read = (~(cmdBytes[0] >> 2) & 0x0F);

#ifdef _DEBUG_MODE_
        if (rleEnabled)
            Serial_Debug_Port.println("RLE Compression enable");
        else
            Serial_Debug_Port.println("Non-RLE Operation");

        Serial_Debug_Port.printf("Demux %c\r\n", cmdBytes[0] & 0x01 ? 'Y' : 'N');
        Serial_Debug_Port.printf("Filter %c\r\n", cmdBytes[0] & 0x02 ? 'Y' : 'N');
        Serial_Debug_Port.printf("Channels to read: 0x%X \r\n", channels_to_read);
        Serial_Debug_Port.printf("External Clock %c\r\n", cmdBytes[0] & 0x40 ? 'Y' : 'N');
        Serial_Debug_Port.printf("inv_capture_clock %c\r\n", cmdBytes[0] & 0x80 ? 'Y' : 'N');
#endif
        break;

    case SUMP_GET_METADATA:
        get_metadata();
        break;
    case SUMP_SELF_TEST:
        break;
    default:
#ifdef _DEBUG_MODE_
        Serial_Debug_Port.printf("Unrecognized cmd 0x%02X\r\n", cmdByte);
#endif
        getCmd(cmdBytes);
        break;
    }
}


void LogicAnalyzer::getCmd(byte *cmdBytes)
{
    delay(10);
    for (int i = 0; i < 4; ++i)
    {
        cmdBytes[i] = OLS_Port.read();
    }
#ifdef _DEBUG_MODE_
    Serial_Debug_Port.printf("CMDs ");
    for (int q = 0; q < 4; q++)
    {
        Serial_Debug_Port.printf(" 0x%02X", cmdBytes[q]);
    }
    Serial_Debug_Port.println();
#endif
}

void LogicAnalyzer::get_metadata()
{
    /* device name */
    OLS_Port.write((uint8_t)0x01);
    // OLS_Port.write("AGLAMv0");
    OLS_Port.write("ESP32 Logic Analyzer v0.31");
    OLS_Port.write((uint8_t)0x00);

    /* firmware version */
    OLS_Port.write((uint8_t)0x02);
    OLS_Port.print("0.10");
    OLS_Port.write((uint8_t)0x00);

    /* sample memory */
    OLS_Port.write((uint8_t)0x21);
    uint32_t capture_size = CAPTURE_SIZE;
    OLS_Port.write((uint8_t)(capture_size >> 24) & 0xFF);
    OLS_Port.write((uint8_t)(capture_size >> 16) & 0xFF);
    OLS_Port.write((uint8_t)(capture_size >> 8) & 0xFF);
    OLS_Port.write((uint8_t)(capture_size >> 0) & 0xFF);

    /* sample rate (20MHz) */
    uint32_t capture_speed = 20e6;
    OLS_Port.write((uint8_t)0x23);
    OLS_Port.write((uint8_t)(capture_speed >> 24) & 0xFF);
    OLS_Port.write((uint8_t)(capture_speed >> 16) & 0xFF);
    OLS_Port.write((uint8_t)(capture_speed >> 8) & 0xFF);
    OLS_Port.write((uint8_t)(capture_speed >> 0) & 0xFF);

    /* number of probes */
    OLS_Port.write((uint8_t)0x40);
    // OLS_Port.write((uint8_t)0x08);//8
    // OLS_Port.write((uint8_t)0x10);//16
    // OLS_Port.write((uint8_t)0x20);//32
    OLS_Port.write((uint8_t)CAPTURE_BUS_BITS_DEFAULT);

    /* protocol version (2) */
    OLS_Port.write((uint8_t)0x41);
    OLS_Port.write((uint8_t)0x02);

    /* end of data */
    OLS_Port.write((uint8_t)0x00);
}

void LogicAnalyzer::setupDelay()
{
    double rate = 100000000.0 / (divider + 1.0);
    enable_out_clock((int)rate);
#ifdef _DEBUG_MODE_
    Serial_Debug_Port.printf("Capture Speed : %.2f Mhz\r\n", rate / 1000000.0);
#endif
}

void LogicAnalyzer::captureMilli()
{
#ifdef _DEBUG_MODE_
    Serial_Debug_Port.printf("FreeHeap         :%u\r\n", ESP.getFreeHeap());
    Serial_Debug_Port.printf("FreeHeap 64 Byte :%u\r\n", heap_caps_get_largest_free_block(64));
    Serial_Debug_Port.printf("Triger Values 0x%X\r\n", trigger_values);
    Serial_Debug_Port.printf("Triger        0x%X\r\n", trigger);
#endif
    digitalWrite(LED_PIN, HIGH);


    ESP_LOGD(TAG, "dma_sample_count: %d", s_state->dma_sample_count);
    rle_init();

#if defined(CONFIG_IDF_TARGET_ESP32S3)
    if (readCount > s_state->dma_sample_count)
        readCount = s_state->dma_sample_count;
#endif
    const auto capture_result = capture_backend::capture(this, 2000);
#if defined(CONFIG_IDF_TARGET_ESP32S3) && defined(_DEBUG_MODE_)
    const auto snap = capture_backend_esp32s3::debug_snapshot();
    if (capture_result.done && readCount >= 4 && s_state && s_state->dma_buf && s_state->dma_buf[0])
    {
        uint8_t *raw = reinterpret_cast<uint8_t *>(s_state->dma_buf[0]);
        Serial_Debug_Port.printf(
            "S3RUN done=%u desc=%u ready=%u eof=%u last=0x%08lX first=0x%08lX buf=%02X %02X %02X %02X %02X %02X %02X %02X\r\n",
            capture_result.done ? 1 : 0,
            static_cast<unsigned>(capture_result.completed_desc_count),
            snap.dma_ready ? 1 : 0,
            static_cast<unsigned>(snap.eof_count),
            static_cast<unsigned long>(snap.last_eof_desc),
            static_cast<unsigned long>(snap.last_first_word),
            raw[0], raw[1], raw[2], raw[3], raw[4], raw[5], raw[6], raw[7]);
        Serial_Debug_Port.flush();
    }
    else
    {
        Serial_Debug_Port.printf(
            "S3RUN done=%u desc=%u ready=%u eof=%u last=0x%08lX first=0x%08lX buf=NA\r\n",
            capture_result.done ? 1 : 0,
            static_cast<unsigned>(capture_result.completed_desc_count),
            snap.dma_ready ? 1 : 0,
            static_cast<unsigned>(snap.eof_count),
            static_cast<unsigned long>(snap.last_eof_desc),
            static_cast<unsigned long>(snap.last_first_word));
        Serial_Debug_Port.flush();
    }
#endif

    digitalWrite(LED_PIN, LOW);
#if defined(CONFIG_IDF_TARGET_ESP32S3)
    if (!capture_result.done)
        return;
    if (!rleEnabled) {
        uint8_t packet[512];
        size_t used = 0;
        const size_t pairs = s_state->dma_sample_per_desc;
        for (size_t i = readCount / 2; i-- > 0;) {
            const auto &p = s_state->dma_buf[i / pairs][i % pairs];
            if (channels_to_read & 1) packet[used++] = p.sample1;
            if (channels_to_read & 2) packet[used++] = p.unused1;
            if (channels_to_read & 1) packet[used++] = p.sample2;
            if (channels_to_read & 2) packet[used++] = p.unused2;
            if (used == sizeof(packet) || !i) {
                size_t sent = 0;
                while (sent < used) {
                    size_t n = OLS_Port.write(packet + sent, used - sent);
                    if (!n) return;
                    sent += n;
                }
                used = 0;
            }
        }
        OLS_Port.flush();
        return;
    }
#endif
    yield();
#ifdef _DEBUG_MODE_
    Serial_Debug_Port.printf("ReadCount:  %d complete\r\n", readCount);
    Serial_Debug_Port.printf("DMA Desc Current: %d\r\n", s_state->dma_desc_cur);
#endif
    ESP_LOGD(TAG, "Copying buffer.");

    int filled_desc = ceil((readCount / 2.0) / s_state->dma_sample_per_desc);
    int filled_sample_offset = ((readCount / 2) % s_state->dma_sample_per_desc); //((readCount - 1) % s_state->dma_val_per_desc) % s_state->dma_sample_per_desc;
    int filled_full_sample_offset = s_state->dma_sample_per_desc;
    int tx_count = 0;
#ifdef _DEBUG_MODE_
    Serial_Debug_Port.printf("used_desc = %d\r\n", filled_desc);
    Serial_Debug_Port.printf("used_sample_offset = %d\r\n", filled_sample_offset);

    Serial_Debug_Port.printf("\r\nDMA Times:");
    for (int i = 0; i < time_debug_indice_lenght; i++)
    {
        Serial_Debug_Port.printf("%u\t", time_debug_indice_dma[i] - time_debug_indice_dma[0]);
    }

    Serial_Debug_Port.printf("\r\nRLE Times:");
    for (int i = 0; i < time_debug_indice_lenght; i++)
    {
        Serial_Debug_Port.printf("%u\t", time_debug_indice_rle[i] - time_debug_indice_dma[0]);
        // Serial_Debug_Port.printf( "%u\t", time_debug_indice_rle[i]-time_debug_indice_dma[0] );
    }

    Serial_Debug_Port.printf("\r\nDone\r\n");
    Serial_Debug_Port.flush();
#endif

    filled_desc--;
    filled_full_sample_offset--;
    if (filled_sample_offset-- == 0)
        filled_sample_offset = filled_full_sample_offset;

    capture_dma_elem_t cur;

    /*
      Serial_Debug_Port.printf("\r\nRAW BlocX \r\n");
      for ( int i = 0 ; i < 100 ; i++ ){
         cur = (capture_dma_elem_t&)s_state->dma_buf[0][i];
         Serial_Debug_Port.printf("0x%X, ", cur.sample2);
         Serial_Debug_Port.printf("0x%X, ", cur.sample1);
       }

      Serial_Debug_Port.printf("\r\nRAW Block InpuX:\r\n");
      for ( int i = 0 ; i < 400 ; i+=2 ){
         uint8_t *crx = (uint8_t*)s_state->dma_buf[0];
         Serial_Debug_Port.printf("0x%X, ", *(crx+i) );
         }
       Serial_Debug_Port.println();
    */

    if (s_state->dma_desc_triggered < 0)
    {                                    // if not triggered mode,
        s_state->dma_desc_triggered = 0; // first desc is 0
        ESP_LOGD(TAG, "Normal TX");
    }
    else
        ESP_LOGD(TAG, "Triggered TX");

    // At SUMP protocol, you need to replay cache in LIFO, not FIFO... So send samples from end, not from start...

    if (rleEnabled)
    {
        ESP_LOGD(TAG, "RLE TX");
        int rle_fill = (rle_buff_p - rle_buff);
#ifdef _DEBUG_MODE_
        Serial_Debug_Port.printf("RLE Buffer = %d bytes\r\n", rle_fill);
#endif
        uint32_t rle_sample_count = 0;
        uint32_t rle_sample_req_count = 0;

        for (int i = 0; i < rle_fill; i++)
        {
#if ALLOW_ZERO_RLE
            if (i % 2 != 0)
            {
                rle_sample_count += rle_buff[i];
                if (readCount > rle_sample_count)
                    rle_sample_req_count = i;
            }

#else
#endif
        }
#ifdef _DEBUG_MODE_
        Serial_Debug_Port.printf("Total RLE Sample Count = %d\r\n", rle_sample_count);
        Serial_Debug_Port.printf("Total RLE Sample Req Count = %d\r\n", rle_sample_req_count);
#endif
        /*
            for(int i=0; i<32 ; i++){
             Serial_Debug_Port.printf("Processing DMA Desc: %d", i);
             fast_rle_block_encode_asm( (uint8_t*)s_state->dma_buf[i], s_state->dma_buf_width);
             if( rle_buff_p-rle_buff > rle_size - 4000 )
              break;
             }
        */

        if (channels_to_read == 3)
        {
            int a = 0;
#ifdef _DEBUG_MODE_
            Serial_Debug_Port.printf("Debug RLE BUFF:");
            for (int i = 0; i < 50; i++)
            {
                Serial_Debug_Port.printf("0x%X ", rle_buff[i]);
            }
            Serial_Debug_Port.printf("\r\n");
#endif

#if ALLOW_ZERO_RLE
            for (int i = rle_fill - 4; i >= 0; i -= 4)
            {
                // for( int i =  rle_sample_req_count;  i>=0 ; i-=2  ){
                // if( rle_buff[i+1] !=0 )

                OLS_Port.write(rle_buff[i + 2] | 0x00); // Count sent first
                OLS_Port.write(rle_buff[i + 3] | 0x80); // Count sent later
                OLS_Port.write(rle_buff[i + 0] & 0xFF); // Value sent first
                OLS_Port.write(rle_buff[i + 1] & 0x7F); // Value sent later
            }
#else
            for (int i = rle_fill - 2; i >= 0; i -= 2)
            {
                OLS_Port.write(rle_buff[i]);
                OLS_Port.write(rle_buff[i + 1]);
            }

#endif
        }

        else
        {
// The buffer need to send from end to start due OLS protocol...
#if ALLOW_ZERO_RLE
            // for( int i =  0 ;  i < readCount - rle_sample_req_count ; i++  )
            //   OLS_Port.write( 0 );

            for (int i = rle_fill - 2; i >= 0; i -= 2)
            {
                // for( int i =  rle_sample_req_count;  i>=0 ; i-=2  ){
                if (rle_buff[i + 1] != 0)
                    OLS_Port.write(rle_buff[i + 1] | 0x80); // Count sent first
                OLS_Port.write(rle_buff[i + 0] & 0x7F);     // Value sent later
            }
#else
            // for( int i =  (rle_buff_p - rle_buff)-1;  i>=0 ; i--  ){
            for (int i = rle_fill - 1; i >= 0; i--)
            {
                OLS_Port.write(rle_buff[i]);
            }

#endif
        }

        /*

            for( int i = 0  ;  i < 200  ; i++  )
             OLS_Port.write( 8 );

            for( int i = s_state->dma_buf_width ;  i > 0   ; i-=4  ){
               //OLS_Port.write( *(((uint8_t*)s_state->dma_buf[0])+i) & 0x7F );
               uint8_t *crx = (uint8_t*)s_state->dma_buf[0];
               OLS_Port.write( *(crx+i+0) );
               OLS_Port.write( *(crx+i+2) );
             }
        */
        /*
        for( int i = (rle_buff_p - rle_buff)-2; i > 0  ; i-=2  ){
          OLS_Port.write( rle_buff[i+1] -1 | 0x80 ) ;
          OLS_Port.write( rle_buff[i+0] & 0x7F ) ;
          }
          */
        /*
        for( int i = 0  ;  i < 200  ; i++  )
         OLS_Port.write( 8 );


        for ( int i =  filled_sample_full_offset ; i >= 0 ; i-- ) {
            cur = s_state->dma_buf[0][i];
            if (channels_to_read == 1) {
              OLS_Port.write(cur.sample2);
              OLS_Port.write(cur.sample1);
            }
            }
        */

        /*
        int x0 = readCount - (rle_buff_p-rle_buff)/2;
        for( int i = 0; i < x0 ; i+=2 ){
          OLS_Port.write( ((i/2)%2 ) | 0x80 );
          OLS_Port.write( (i/2)%2 );
        }
    */
    }
    else
    {
        for (int j = filled_desc; j >= 0; j--)
        {
            ESP_LOGD(TAG, "filled_buff trgx = %d", (j + s_state->dma_desc_triggered + s_state->dma_desc_count) % s_state->dma_desc_count);
            digitalWrite(LED_PIN, !digitalRead(LED_PIN));
            // for( int i=s_state->dma_buf_width/4 - 1; i >=0 ; i-- ){

            if (0)
            {
                j == filled_desc ? filled_sample_offset : filled_full_sample_offset;
                // int descnum=j +s_state->dma_desc_triggered +s_state->dma_desc_count) % s_state->dma_desc_count][i];

                // dmabuff_compresser_ch1( s_state->dma_buf[descnum] );

                // OLS_Port.write(s_state->dma_buf[descnum]);
            }
            else
                for (int i = (j == filled_desc ? filled_sample_offset : filled_full_sample_offset); i >= 0; i--)
                {
                    // Serial.printf( "%02X %02X ", s_state->dma_buf[j][i].sample1,  s_state->dma_buf[j][i].sample2 );
                    cur = s_state->dma_buf[(j + s_state->dma_desc_triggered + s_state->dma_desc_count) % s_state->dma_desc_count][i];

                    // uint8_t* cx = (uint8_t*)&cur.val;
                    // ESP_LOGD(TAG, "cur [0-4]    %02X %02X %02X %02X", cx[0],cx[1],cx[2],cx[3] );
                    // ESP_LOGD(TAG, "cur u1s1u2s2 %02X %02X %02X %02X", cur.unused1,cur.sample1,cur.unused2,cur.sample2 );

                    if (channels_to_read == 1)
                    {
                        OLS_Port.write(cur.sample2);
                        OLS_Port.write(cur.sample1);
                        OLS_Port.flush();
                        yield();
                    }
                    else if (channels_to_read == 2)
                    {
                        OLS_Port.write(cur.unused2);
                        OLS_Port.write(cur.unused1);
                        OLS_Port.flush();
                        yield();
                    }
                    else if (channels_to_read == 3)
                    {
                        OLS_Port.write(cur.sample2);
                        OLS_Port.write(cur.unused2);
                        OLS_Port.write(cur.sample1);
                        OLS_Port.write(cur.unused1);
                        OLS_Port.flush();
                        yield();
                    }
                    tx_count += 2;
                    // vTaskDelay(1);
                    if (tx_count >= readCount)
                    {
#ifdef _DEBUG_MODE_
                        Serial_Debug_Port.printf("BRexit triggered.");
#endif
                        goto brexit;
                    }
                }
            vTaskDelay(1);
        }
    }
brexit:
    // ESP_LOGD(TAG, "TX_Count: %d", tx_count);
    ESP_LOGD(TAG, "End. TX: %d", tx_count);
    digitalWrite(LED_PIN, LOW);
}

void LogicAnalyzer::gpio_setup_in(int gpio, int sig, int inv)
{
#if !defined(CONFIG_IDF_TARGET_ESP32S3)
    (void)inv;
    if (gpio == -1)
        return;
    PIN_FUNC_SELECT(GPIO_PIN_MUX_REG[gpio], PIN_FUNC_GPIO);
    gpio_set_direction((gpio_num_t)gpio, (gpio_mode_t)GPIO_MODE_DEF_INPUT);
    // gpio_matrix_in(gpio, sig, inv, false);
    gpio_matrix_in(gpio, sig, false);
#else
    (void)gpio;
    (void)sig;
    (void)inv;
#endif
}

void LogicAnalyzer::enable_out_clock(uint32_t freq_in_hz)
{
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(CLK_OUT, freq_in_hz, 1);
    ledcWrite(CLK_OUT, 1);
#else
    ledcSetup(0, freq_in_hz, 1);
    ledcAttachPin(CLK_OUT, 0);    
    ledcWrite(0, 1);
#endif
    delay(10);
}
