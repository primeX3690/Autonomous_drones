#ifdef NDEBUG
#undef NDEBUG
#endif
#include "security/pqc_crypto.hpp"
#include <cassert>
#include <string>
#include <vector>
int main(){
 Security::PostQuantumCrypto crypto;
#if defined(AERO_CRYPTO_UNAVAILABLE)
 assert(!crypto.init());
 assert(!crypto.ready());
 std::vector<std::uint8_t> output{1U, 2U, 3U};
 const std::uint8_t byte=0U;
 assert(!crypto.encrypt_packet(&byte,1U,output));
 assert(output.empty());
 output={1U, 2U, 3U};
 assert(!crypto.decrypt_packet(&byte,1U,output));
 assert(output.empty());
 return 0;
#else
 if(!crypto.init()||!crypto.establish_demo_session()) return 77; // provider lacks ML-KEM: explicit skip, never fallback
 const std::string message="IISc aerospace secure telemetry test";
 std::vector<std::uint8_t> encrypted,plain;
 assert(crypto.encrypt_packet(reinterpret_cast<const std::uint8_t*>(message.data()),message.size(),encrypted));
 assert(crypto.decrypt_packet(encrypted.data(),encrypted.size(),plain));
 assert(std::string(plain.begin(),plain.end())==message);
 encrypted.back()^=0x01;
 std::vector<std::uint8_t> rejected;
 assert(!crypto.decrypt_packet(encrypted.data(),encrypted.size(),rejected));
 return 0;
#endif
}
