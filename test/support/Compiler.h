#ifndef TEST_SUPPORT_COMPILER_H
#define TEST_SUPPORT_COMPILER_H

#include <cstdio>
#include <string>
#include <unity.h>

// What the compiler says about a header with these arguments, in the language version of the firmware; empty
// when it builds.
inline std::string compilerOutput(const std::string &arguments) {
    FILE *compiler = popen(("g++ -std=c++11 -fsyntax-only -x c++ " + arguments + " 2>&1").c_str(), "r");
    TEST_ASSERT_NOT_NULL(compiler);
    std::string output;
    char part[256];
    while (fgets(part, sizeof(part), compiler))
        output += part;
    return pclose(compiler) == 0 ? "" : output;
}

#endif // TEST_SUPPORT_COMPILER_H
