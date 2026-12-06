#include "security/hardware_enclave.hpp"
namespace Security {
bool HardwareEnclave::init_hsm(bool pass){initialized_=pass;keys_wiped_=false;return initialized_;}
bool HardwareEnclave::verify_secure_boot(bool verified) const{return initialized_&&verified;}
void HardwareEnclave::trigger_antitamper_wipe(){keys_wiped_=true;initialized_=false;}
}
