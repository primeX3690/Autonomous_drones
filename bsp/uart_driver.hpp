


#ifndef UART_DRIVER_HPP
#define UART_DRIVER_HPP

#include <cstdint>

namespace UARTDriver {
    void init(uint32_t baud_rate);
    void send_byte(uint8_t data);
    uint8_t receive_byte();
    bool is_data_available();
}

#endif // UART_DRIVER_HPP