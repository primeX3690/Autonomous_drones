#include "uart_driver.hpp"
namespace UARTDriver {
void init(std::uint32_t) {}
void send_byte(std::uint8_t) {}
std::uint8_t receive_byte(){return 0;}
bool is_data_available(){return false;}
}
