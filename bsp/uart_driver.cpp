#include "uart_driver.hpp"

#include <array>

namespace UARTDriver {
namespace {

struct RingBuffer {
    std::array<std::uint8_t, ring_buffer_capacity> data{};
    std::size_t head{0U};
    std::size_t tail{0U};
    std::size_t count{0U};

    void clear() {
        head = 0U;
        tail = 0U;
        count = 0U;
    }

    bool push(std::uint8_t byte) {
        if (count >= ring_buffer_capacity) return false;
        data[head] = byte;
        head = (head + 1U) % ring_buffer_capacity;
        ++count;
        return true;
    }

    bool pop(std::uint8_t& byte) {
        if (count == 0U) return false;
        byte = data[tail];
        tail = (tail + 1U) % ring_buffer_capacity;
        --count;
        return true;
    }
};

RingBuffer g_tx_ring;
RingBuffer g_rx_ring;
std::uint32_t g_baud_rate = 921600U;
bool g_loopback = false;

} // namespace

void init(std::uint32_t baud_rate) {
    g_baud_rate = baud_rate == 0U ? 921600U : baud_rate;
    g_tx_ring.clear();
    g_rx_ring.clear();
}

void send_byte(std::uint8_t data) {
    (void)g_tx_ring.push(data);
    if (g_loopback) {
        (void)g_rx_ring.push(data);
    }
}

std::uint8_t receive_byte() {
    std::uint8_t value = 0U;
    (void)g_rx_ring.pop(value);
    return value;
}

bool is_data_available() {
    return g_rx_ring.count > 0U;
}

void set_loopback(bool enabled) {
    g_loopback = enabled;
}

std::size_t write_bytes(const std::uint8_t* data, std::size_t length) {
    if (data == nullptr) return 0U;
    std::size_t written = 0U;
    for (std::size_t i = 0U; i < length; ++i) {
        if (!g_tx_ring.push(data[i])) break;
        if (g_loopback) {
            (void)g_rx_ring.push(data[i]);
        }
        ++written;
    }
    return written;
}

std::size_t read_bytes(std::uint8_t* out, std::size_t max_length) {
    if (out == nullptr) return 0U;
    std::size_t read_count = 0U;
    while (read_count < max_length) {
        std::uint8_t b = 0U;
        if (!g_rx_ring.pop(b)) break;
        out[read_count++] = b;
    }
    return read_count;
}

bool push_rx_byte(std::uint8_t data) {
    return g_rx_ring.push(data);
}

bool pop_tx_byte(std::uint8_t& data) {
    return g_tx_ring.pop(data);
}

std::size_t tx_available() {
    return g_tx_ring.count;
}

std::size_t rx_available() {
    return g_rx_ring.count;
}

std::uint32_t configured_baud_rate() {
    return g_baud_rate;
}

} // namespace UARTDriver
