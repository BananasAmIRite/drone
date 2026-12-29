#include "sx126x.h"
#include "sx126x_regs.h"
#include "lr62e_stm32.h"
#include "drone_io.hpp"

// Defined in Core/Src/main.c
extern SPI_HandleTypeDef hspi2;

// Radio settings. Everything here except the power has to be the same on the ground station.
// The module is certified for 902-928 MHz at 500 kHz bandwidth. A higher spreading factor
// reaches further, but each step up roughly doubles the time a packet takes.
static constexpr uint32_t RADIO_FREQUENCY_HZ = 915000000;
static constexpr sx126x_lora_sf_t RADIO_SPREADING_FACTOR = SX126X_LORA_SF7;
static constexpr sx126x_lora_bw_t RADIO_BANDWIDTH = SX126X_LORA_BW_500;
static constexpr sx126x_lora_cr_t RADIO_CODING_RATE = SX126X_LORA_CR_4_5;
static constexpr uint16_t RADIO_PREAMBLE_SYMBOLS = 8;
static constexpr uint8_t RADIO_SYNC_WORD = 0x12; // private network
static constexpr int8_t RADIO_POWER_DBM = 22;    // -9 to 22

static constexpr int8_t RADIO_ERROR = -1;

// Semtech's driver passes this to the sx126x_hal_* functions, which do not need it
static const void* const NO_CONTEXT = nullptr;

static bool sending = false;
static uint32_t send_start_ms;
static uint32_t send_timeout_ms;

static sx126x_mod_params_lora_t modulation() {
    sx126x_mod_params_lora_t params = {};
    params.sf = RADIO_SPREADING_FACTOR;
    params.bw = RADIO_BANDWIDTH;
    params.cr = RADIO_CODING_RATE;
    // needed when one symbol takes longer than about 16 ms
    params.ldro = ((1000UL << RADIO_SPREADING_FACTOR) / sx126x_get_lora_bw_in_hz(RADIO_BANDWIDTH) >= 16) ? 1 : 0;
    return params;
}

// length: size of the packet to send, or the longest one to accept
static sx126x_pkt_params_lora_t packet_format(uint8_t length) {
    sx126x_pkt_params_lora_t params = {};
    params.preamble_len_in_symb = RADIO_PREAMBLE_SYMBOLS;
    params.header_type = SX126X_LORA_PKT_EXPLICIT;
    params.pld_len_in_bytes = length;
    params.crc_is_on = true;
    params.invert_iq_is_on = false;
    return params;
}

static int8_t start_listening() {
    const sx126x_pkt_params_lora_t format = packet_format(RadioPacket::MAX_LENGTH);

    sx126x_status_t status = sx126x_set_lora_pkt_params(NO_CONTEXT, &format);
    if (status != SX126X_STATUS_OK) return status;
    return sx126x_set_rx_with_timeout_in_rtc_step(NO_CONTEXT, SX126X_RX_CONTINUOUS);
}

static int8_t configure() {
    sx126x_status_t status;

    status = sx126x_set_standby(NO_CONTEXT, SX126X_STANDBY_CFG_RC);
    if (status != SX126X_STATUS_OK) return status;
    status = sx126x_set_dio2_as_rf_sw_ctrl(NO_CONTEXT, true);
    if (status != SX126X_STATUS_OK) return status;
    status = sx126x_cal_img_in_mhz(NO_CONTEXT, 902, 928);
    if (status != SX126X_STATUS_OK) return status;

    status = sx126x_set_pkt_type(NO_CONTEXT, SX126X_PKT_TYPE_LORA);
    if (status != SX126X_STATUS_OK) return status;
    status = sx126x_set_rf_freq(NO_CONTEXT, RADIO_FREQUENCY_HZ);
    if (status != SX126X_STATUS_OK) return status;

    // SX1262 amplifier settings for up to +22 dBm, from its datasheet
    sx126x_pa_cfg_params_t amplifier = {};
    amplifier.pa_duty_cycle = 0x04;
    amplifier.hp_max = 0x07;
    amplifier.device_sel = 0x00;
    amplifier.pa_lut = 0x01;
    status = sx126x_set_pa_cfg(NO_CONTEXT, &amplifier);
    if (status != SX126X_STATUS_OK) return status;
    status = sx126x_cfg_tx_clamp(NO_CONTEXT);
    if (status != SX126X_STATUS_OK) return status;
    status = sx126x_set_tx_params(NO_CONTEXT, RADIO_POWER_DBM, SX126X_RAMP_200_US);
    if (status != SX126X_STATUS_OK) return status;

    const sx126x_mod_params_lora_t mod = modulation();
    status = sx126x_set_lora_mod_params(NO_CONTEXT, &mod);
    if (status != SX126X_STATUS_OK) return status;
    status = sx126x_set_lora_sync_word(NO_CONTEXT, RADIO_SYNC_WORD);
    if (status != SX126X_STATUS_OK) return status;
    status = sx126x_set_buffer_base_address(NO_CONTEXT, 0, 0);
    if (status != SX126X_STATUS_OK) return status;
    status = sx126x_cfg_rx_boosted(NO_CONTEXT, true);
    if (status != SX126X_STATUS_OK) return status;

    const uint16_t events = SX126X_IRQ_TX_DONE | SX126X_IRQ_RX_DONE | SX126X_IRQ_TIMEOUT;
    status = sx126x_set_dio_irq_params(NO_CONTEXT, events | SX126X_IRQ_CRC_ERROR, events, 0, 0);
    if (status != SX126X_STATUS_OK) return status;
    return sx126x_clear_irq_status(NO_CONTEXT, SX126X_IRQ_ALL);
}

int8_t DroneIO::radio_init() {
    sending = false;
    lr62e_assignSPI(&hspi2);
    lr62e_antenna_on();

    sx126x_status_t status = sx126x_reset(NO_CONTEXT);
    if (status != SX126X_STATUS_OK) return status;

    // The chip has no ID register, so check one that has a known value after a reset
    uint8_t sync_word[2];
    status = sx126x_read_register(NO_CONTEXT, SX126X_REG_LR_SYNCWORD, sync_word, sizeof(sync_word));
    if (status != SX126X_STATUS_OK) return status;
    if (sync_word[0] != 0x14 || sync_word[1] != 0x24) return RADIO_ERROR;

    int8_t result = configure();
    if (result != 0) return result;
    result = start_listening();
    if (result != 0) return result;

    // Listening needs the crystal and the frequency synthesizer, so this catches faults in either
    sx126x_errors_mask_t errors;
    status = sx126x_get_device_errors(NO_CONTEXT, &errors);
    if (status != SX126X_STATUS_OK) return status;
    sx126x_chip_status_t chip;
    status = sx126x_get_status(NO_CONTEXT, &chip);
    if (status != SX126X_STATUS_OK) return status;
    return (errors == 0 && chip.chip_mode == SX126X_CHIP_MODE_RX) ? 0 : RADIO_ERROR;
}

int8_t DroneIO::radio_send(const uint8_t* data, uint8_t length) {
    if (data == nullptr || length == 0) return RADIO_ERROR;
    if (sending) return RADIO_BUSY;
    // A packet has arrived and sending would overwrite it. Read it first.
    if (lr62e_event_pending()) return RADIO_BUSY;

    const sx126x_pkt_params_lora_t format = packet_format(length);
    const sx126x_mod_params_lora_t mod = modulation();
    const uint32_t chip_timeout_ms = 2 * sx126x_get_lora_time_on_air_in_ms(&format, &mod) + 10;

    sx126x_status_t status = sx126x_set_standby(NO_CONTEXT, SX126X_STANDBY_CFG_RC);
    if (status == SX126X_STATUS_OK) status = sx126x_clear_irq_status(NO_CONTEXT, SX126X_IRQ_ALL);
    if (status == SX126X_STATUS_OK) status = sx126x_set_lora_pkt_params(NO_CONTEXT, &format);
    if (status == SX126X_STATUS_OK) status = sx126x_write_buffer(NO_CONTEXT, 0, data, length);
    if (status == SX126X_STATUS_OK) status = sx126x_set_tx(NO_CONTEXT, chip_timeout_ms);
    if (status != SX126X_STATUS_OK) {
        start_listening();
        return status;
    }

    sending = true;
    send_start_ms = HAL_GetTick();
    send_timeout_ms = chip_timeout_ms + 50; // the chip's own timeout should come first
    return 0;
}

int8_t DroneIO::radio_receive(RadioPacket& packet) {
    packet.available = false;

    if (!lr62e_event_pending()) {
        if (sending && HAL_GetTick() - send_start_ms > send_timeout_ms) {
            sending = false;
            return RADIO_ERROR; // the radio stopped responding
        }
        return 0;
    }

    sx126x_irq_mask_t events = 0;
    sx126x_status_t status = sx126x_get_and_clear_irq_status(NO_CONTEXT, &events);
    if (status != SX126X_STATUS_OK) return status;

    if (sending) {
        sending = false;
        const int8_t result = start_listening();
        if (result != 0) return result;
        return (events & SX126X_IRQ_TX_DONE) ? 0 : RADIO_ERROR;
    }

    if (!(events & SX126X_IRQ_RX_DONE) || (events & SX126X_IRQ_CRC_ERROR)) return 0;

    sx126x_rx_buffer_status_t buffer;
    status = sx126x_get_rx_buffer_status(NO_CONTEXT, &buffer);
    if (status != SX126X_STATUS_OK) return status;
    sx126x_pkt_status_lora_t signal;
    status = sx126x_get_lora_pkt_status(NO_CONTEXT, &signal);
    if (status != SX126X_STATUS_OK) return status;
    if (buffer.pld_len_in_bytes == 0) return 0;
    status = sx126x_read_buffer(NO_CONTEXT, buffer.buffer_start_pointer, packet.data, buffer.pld_len_in_bytes);
    if (status != SX126X_STATUS_OK) return status;

    packet.length = buffer.pld_len_in_bytes;
    packet.rssi_dbm = signal.rssi_pkt_in_dbm;
    packet.snr_db = signal.snr_pkt_in_db;
    packet.available = true;
    return 0;
}
