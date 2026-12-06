#ifndef PQC_CRYPTO_HPP
#define PQC_CRYPTO_HPP
#include <cstddef>
#include <cstdint>
#include <vector>
struct evp_pkey_st;
namespace Security {
class PostQuantumCrypto {
public:
 PostQuantumCrypto()=default; ~PostQuantumCrypto();
 PostQuantumCrypto(const PostQuantumCrypto&)=delete; PostQuantumCrypto& operator=(const PostQuantumCrypto&)=delete;
 bool init(); // Requires the OpenSSL ML-KEM-768 provider; fails closed otherwise.
 bool establish_demo_session(); // Local loopback KEM demonstration; not a peer protocol.
 bool encrypt_packet(const std::uint8_t* plaintext,std::size_t len,std::vector<std::uint8_t>& output) const;
 bool decrypt_packet(const std::uint8_t* input,std::size_t len,std::vector<std::uint8_t>& plaintext) const;
 bool ready() const { return ready_; }
private:
 evp_pkey_st* key_{nullptr};
 std::uint8_t session_key_[32]{};
 bool ready_{false};
};
}
#endif
