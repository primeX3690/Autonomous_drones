#include "security/pqc_crypto.hpp"
#if defined(AERO_WITH_OPENSSL)
#include <openssl/evp.h>
#include <openssl/crypto.h>
#include <openssl/rand.h>
#include <openssl/kdf.h>
#include <algorithm>
#include <climits>
#else
#include <algorithm>
#endif
namespace Security {
#if defined(AERO_WITH_OPENSSL)
namespace {
bool derive_aes_key(const unsigned char* secret,std::size_t secret_len,
                    const unsigned char* salt,std::size_t salt_len,unsigned char* out){
    static constexpr unsigned char info[]="AutonomousAerospaceResearch/secure-telemetry/v1";
    EVP_PKEY_CTX* ctx=EVP_PKEY_CTX_new_id(EVP_PKEY_HKDF,nullptr);
    if(!ctx)return false;
    std::size_t out_len=32;
    bool ok=EVP_PKEY_derive_init(ctx)>0 &&
            EVP_PKEY_CTX_set_hkdf_md(ctx,EVP_sha256())>0 &&
            EVP_PKEY_CTX_set1_hkdf_salt(ctx,salt,static_cast<int>(salt_len))>0 &&
            EVP_PKEY_CTX_set1_hkdf_key(ctx,secret,static_cast<int>(secret_len))>0 &&
            EVP_PKEY_CTX_add1_hkdf_info(ctx,info,static_cast<int>(sizeof(info)-1))>0 &&
            EVP_PKEY_derive(ctx,out,&out_len)>0 && out_len==32;
    EVP_PKEY_CTX_free(ctx);
    return ok;
}
}
PostQuantumCrypto::~PostQuantumCrypto(){ if(key_)EVP_PKEY_free(key_);OPENSSL_cleanse(session_key_,sizeof(session_key_)); }
bool PostQuantumCrypto::init(){
 ready_=false;OPENSSL_cleanse(session_key_,sizeof(session_key_));
 if(key_){EVP_PKEY_free(key_);key_=nullptr;}
 EVP_PKEY_CTX* ctx=EVP_PKEY_CTX_new_from_name(nullptr,"ML-KEM-768",nullptr);
 if(!ctx)return false;
 bool ok=EVP_PKEY_keygen_init(ctx)>0 && EVP_PKEY_generate(ctx,&key_)>0;
 EVP_PKEY_CTX_free(ctx);
 return ok && key_!=nullptr;
}
bool PostQuantumCrypto::establish_demo_session(){
 ready_=false;OPENSSL_cleanse(session_key_,sizeof(session_key_));
 if(!key_)return false;
 EVP_PKEY_CTX* enc=EVP_PKEY_CTX_new(key_,nullptr);if(!enc)return false;
 std::size_t ct_len=0,secret_len=0;
 bool ok=EVP_PKEY_encapsulate_init(enc,nullptr)>0 &&
         EVP_PKEY_encapsulate(enc,nullptr,&ct_len,nullptr,&secret_len)>0;
 std::vector<unsigned char> ct(ct_len),ss(secret_len),ss2(secret_len);
 if(ok)ok=EVP_PKEY_encapsulate(enc,ct.data(),&ct_len,ss.data(),&secret_len)>0;
 EVP_PKEY_CTX_free(enc);
 EVP_PKEY_CTX* dec=EVP_PKEY_CTX_new(key_,nullptr);
 if(!dec){OPENSSL_cleanse(ss.data(),ss.size());OPENSSL_cleanse(ss2.data(),ss2.size());return false;}
 std::size_t secret2_len=ss2.size();
 ok=ok && EVP_PKEY_decapsulate_init(dec,nullptr)>0 &&
    EVP_PKEY_decapsulate(dec,ss2.data(),&secret2_len,ct.data(),ct_len)>0;
 EVP_PKEY_CTX_free(dec);
 std::uint8_t salt[32]{};
 if(ok && secret_len==secret2_len && secret_len>0){
   ok=CRYPTO_memcmp(ss.data(),ss2.data(),secret_len)==0 && RAND_bytes(salt,static_cast<int>(sizeof(salt)))==1 &&
      derive_aes_key(ss.data(),secret_len,salt,sizeof(salt),session_key_);
 }
 OPENSSL_cleanse(salt,sizeof(salt));
 OPENSSL_cleanse(ss.data(),ss.size());OPENSSL_cleanse(ss2.data(),ss2.size());
 ready_=ok;return ok;
}
bool PostQuantumCrypto::encrypt_packet(const std::uint8_t* p,std::size_t n,std::vector<std::uint8_t>& out) const {
 if(!ready_||(!p&&n)||n>static_cast<std::size_t>(INT_MAX))return false;
 constexpr std::size_t nonce_len=12,tag_len=16;
 std::vector<std::uint8_t> tmp(nonce_len+n+tag_len);
 if(RAND_bytes(tmp.data(),static_cast<int>(nonce_len))!=1)return false;
 EVP_CIPHER_CTX* c=EVP_CIPHER_CTX_new();if(!c)return false;
 int l=0,total=0;
 bool ok=EVP_EncryptInit_ex(c,EVP_aes_256_gcm(),nullptr,nullptr,nullptr)==1 &&
 EVP_CIPHER_CTX_ctrl(c,EVP_CTRL_GCM_SET_IVLEN,static_cast<int>(nonce_len),nullptr)==1 &&
 EVP_EncryptInit_ex(c,nullptr,nullptr,session_key_,tmp.data())==1;
 if(ok&&n){ok=EVP_EncryptUpdate(c,tmp.data()+nonce_len,&l,p,static_cast<int>(n))==1;total=l;}
 if(ok){ok=EVP_EncryptFinal_ex(c,tmp.data()+nonce_len+total,&l)==1;total+=l;}
 if(ok)ok=EVP_CIPHER_CTX_ctrl(c,EVP_CTRL_GCM_GET_TAG,static_cast<int>(tag_len),tmp.data()+nonce_len+n)==1;
 EVP_CIPHER_CTX_free(c);if(!ok)return false;out=std::move(tmp);return true;
}
bool PostQuantumCrypto::decrypt_packet(const std::uint8_t* in,std::size_t n,std::vector<std::uint8_t>& out) const {
 constexpr std::size_t nonce_len=12,tag_len=16;
if(!ready_||!in||n<nonce_len+tag_len||n-nonce_len-tag_len>static_cast<std::size_t>(INT_MAX))return false;
 const std::size_t clen=n-nonce_len-tag_len;std::vector<std::uint8_t> tmp(clen);
 EVP_CIPHER_CTX* c=EVP_CIPHER_CTX_new();if(!c)return false;
 int l=0,total=0;
 bool ok=EVP_DecryptInit_ex(c,EVP_aes_256_gcm(),nullptr,nullptr,nullptr)==1 &&
 EVP_CIPHER_CTX_ctrl(c,EVP_CTRL_GCM_SET_IVLEN,static_cast<int>(nonce_len),nullptr)==1 &&
 EVP_DecryptInit_ex(c,nullptr,nullptr,session_key_,in)==1;
 if(ok&&clen){ok=EVP_DecryptUpdate(c,tmp.data(),&l,in+nonce_len,static_cast<int>(clen))==1;total=l;}
 if(ok)ok=EVP_CIPHER_CTX_ctrl(c,EVP_CTRL_GCM_SET_TAG,static_cast<int>(tag_len),const_cast<std::uint8_t*>(in+nonce_len+clen))==1;
 if(ok){ok=EVP_DecryptFinal_ex(c,tmp.data()+total,&l)==1;total+=l;}
 EVP_CIPHER_CTX_free(c);if(!ok){OPENSSL_cleanse(tmp.data(),tmp.size());return false;}tmp.resize(static_cast<std::size_t>(total));out=std::move(tmp);return true;
}
#else
PostQuantumCrypto::~PostQuantumCrypto() {
    std::fill_n(session_key_, sizeof(session_key_), std::uint8_t{0});
}

bool PostQuantumCrypto::init() {
    ready_ = false;
    key_ = nullptr;
    std::fill_n(session_key_, sizeof(session_key_), std::uint8_t{0});
    return false;
}

bool PostQuantumCrypto::establish_demo_session() {
    ready_ = false;
    return false;
}

bool PostQuantumCrypto::encrypt_packet(const std::uint8_t*, std::size_t,
                                       std::vector<std::uint8_t>& output) const {
    output.clear();
    return false;
}

bool PostQuantumCrypto::decrypt_packet(const std::uint8_t*, std::size_t,
                                       std::vector<std::uint8_t>& plaintext) const {
    plaintext.clear();
    return false;
}
#endif
}
