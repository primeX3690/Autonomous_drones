#ifndef HARDWARE_ENCLAVE_HPP
#define HARDWARE_ENCLAVE_HPP
#include <cstdint>
namespace Security {
class HardwareEnclave {
public:
 bool init_hsm(bool simulated_self_test_pass=true);
 bool verify_secure_boot(bool signature_verified) const;
 void trigger_antitamper_wipe();
 bool initialized() const{return initialized_;}
 bool keys_wiped() const{return keys_wiped_;}
private: bool initialized_{false},keys_wiped_{false};
};
}
#endif
