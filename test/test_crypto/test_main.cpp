#include <string>
#include <unity.h>
#include "Log.h"
#include "eQ3_util.h"

// Expected values come from an independent implementation of the keyble
// algorithms (keyble.js translated onto Node's built-in AES), and FIPS-197.

namespace {
std::string bytes(int length, int first) {
    std::string result;
    for (int i = 0; i < length; i++)
        result += (char) (first + i);
    return result;
}

const std::string KEY = bytes(16, 0x00);
const std::string SESSION_NONCE = bytes(8, 0x10);
} // namespace

void setUp() {
    Log::setSink([](const std::string &) {});
}

void tearDown() {}

void test_aes_encrypts_the_fips_197_example_block() {
    // Given the FIPS-197 appendix C.1 plaintext
    std::string plaintext = hexstring_to_string("00112233445566778899aabbccddeeff");
    std::string key = KEY;

    // When it is encrypted
    std::string ciphertext = encrypt_aes_ecb(plaintext, key);

    // Then it matches the published ciphertext
    TEST_ASSERT_EQUAL_STRING("69C4E0D86A7B0430D8CDB78070B4C55A", string_to_hex(ciphertext).c_str());
}

void test_crypt_data_matches_the_reference_for_one_block() {
    // When an 8-byte command payload is encrypted
    std::string encrypted = crypt_data(bytes(8, 0x30), 0x87, SESSION_NONCE, 1, KEY);

    // Then it matches the reference implementation
    TEST_ASSERT_EQUAL_STRING("5D94303CEB4C26ED", string_to_hex(encrypted).c_str());
}

void test_crypt_data_matches_the_reference_across_two_blocks() {
    // When a 23-byte payload is encrypted with a two-byte security counter
    std::string encrypted = crypt_data(bytes(23, 0x40), 0x83, SESSION_NONCE, 0x0102, KEY);

    // Then it matches the reference implementation
    TEST_ASSERT_EQUAL_STRING("773B4A8E14CB7A21F6F18A702933FA5C914965F9D1BD80", string_to_hex(encrypted).c_str());
}

void test_auth_value_matches_the_reference_for_one_block() {
    // When the authentication value of an 8-byte payload is computed
    std::string auth = compute_auth_value(bytes(8, 0x30), 0x87, SESSION_NONCE, 1, KEY);

    // Then it matches the reference implementation
    TEST_ASSERT_EQUAL_STRING("7E94A2EE", string_to_hex(auth).c_str());
}

void test_auth_value_matches_the_reference_across_two_blocks() {
    // When the authentication value of a 23-byte payload is computed
    std::string auth = compute_auth_value(bytes(23, 0x40), 0x83, SESSION_NONCE, 0x0102, KEY);

    // Then it matches the reference implementation
    TEST_ASSERT_EQUAL_STRING("C3B73401", string_to_hex(auth).c_str());
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_aes_encrypts_the_fips_197_example_block);
    RUN_TEST(test_crypt_data_matches_the_reference_for_one_block);
    RUN_TEST(test_crypt_data_matches_the_reference_across_two_blocks);
    RUN_TEST(test_auth_value_matches_the_reference_for_one_block);
    RUN_TEST(test_auth_value_matches_the_reference_across_two_blocks);
    return UNITY_END();
}
