#ifdef ESP_PLATFORM
// AES-128-ECB on the ESP32's hardware AES engine.
#include <hwcrypto/aes.h>
#include <assert.h>
#include <string.h>
#include <sstream>
#include "eQ3_util.h"

// -----------------------------------------------------------------------------
// --[encrypt_aes_ecb]----------------------------------------------------------
// -----------------------------------------------------------------------------
string encrypt_aes_ecb(string &data, string &key) { // input should be padded array
    assert(key.length() == 16);
    assert((data.length() % 16) == 0);
    esp_aes_acquire_hardware();
    esp_aes_context context;
    esp_aes_init(&context);
    unsigned char *aeskey = (unsigned char *) key.c_str();
    esp_aes_setkey(&context, aeskey, 128);
    unsigned char input[16];
    unsigned char output[16];
    std::stringstream output_data;
    for (int i = 0; i < data.length(); i += 16) {
        string inp = data.substr(i, 16);
        memcpy(input, inp.c_str(), 16);
        esp_aes_crypt_ecb(&context, ESP_AES_ENCRYPT, input, output);
        output_data.write((char *) output, 16);
    }
    esp_aes_free(&context);
    esp_aes_release_hardware();
    return output_data.str();
}
#endif // ESP_PLATFORM
