#ifndef UART_DRIVER_HPP
#define UART_DRIVER_HPP

#include <cstddef>
#include <cstdint>

namespace UARTDriver {
    inline constexpr std::size_t ring_buffer_capacity = 2048U;

    void init(uint32_t baud_rate);
    void send_byte(uint8_t data);
    uint8_t receive_byte();
    bool is_data_available();

    // Extended non-blocking HIL/DMA helpers (zero dynamic allocation).
    void set_loopback(bool enabled);
    std::size_t write_bytes(const uint8_t* data, std::size_t length);
    std::size_t read_bytes(uint8_t* out, std::size_t max_length);
    bool push_rx_byte(uint8_t data);
    bool pop_tx_byte(uint8_t& data);
    std::size_t tx_available();
    std::size_t rx_available();
    uint32_t configured_baud_rate();
}

#endif // UART_DRIVER_HPP
