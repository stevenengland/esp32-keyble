#include <cstdio>
#include <cstdlib>
#include <string>
#include <unity.h>

namespace {
std::string checkout; // the folder that the tests run in
std::string folder;   // a new one for each test
std::string project;

// Runs a command in a shell, and returns what it printed without the last line end.
std::string output(const std::string &command) {
    FILE *shell = popen(("set -e; " + command).c_str(), "r");
    TEST_ASSERT_NOT_NULL(shell);
    std::string text;
    char part[256];
    while (fgets(part, sizeof(part), shell))
        text += part;
    TEST_ASSERT_EQUAL_MESSAGE(0, pclose(shell), command.c_str());
    while (!text.empty() && text.back() == '\n')
        text.pop_back();
    return text;
}

// Makes the folder a git repository with everything in it, and returns the name of its commit.
std::string commit(const std::string &directory) {
    return output("cd " + directory + "; git init -q .; git add -A;"
                  "git -c user.name=test -c user.email=test@example.com commit -q --allow-empty -m test;"
                  "git rev-parse --short HEAD");
}

// A worktree of the project. Its .git is a file.
std::string addWorktree() {
    const std::string worktree = folder + "/worktree";
    output("git -C " + project + " worktree add -q -b other " + worktree + " 2>&1");
    return worktree;
}

// What a program shows that is built in this folder with these environment variables.
std::string builtVersion(const std::string &directory, const std::string &environment = "") {
    return output("cd " + directory + "; env " + environment +
                  " pio run > ../build.log 2>&1 || { cat ../build.log >&2; exit 1; }; .pio/build/native/program");
}
} // namespace

// A small project that uses the script as platformio.ini does, and the macro as src/main.cpp does.
void setUp() {
    // What was set for this test run is not meant for the projects in it.
    unsetenv("FIRMWARE_VERSION");
    unsetenv("PLATFORMIO_WORKSPACE_DIR");
    checkout = output("pwd");
    folder = output("mktemp -d");
    project = folder + "/project";
    output("mkdir -p " + project + "/src; cd " + project + "; cp -r " + checkout + "/scripts .; echo .pio > .gitignore;"
           "printf '[env:native]\\nplatform = native\\nextra_scripts = post:scripts/firmware_version.py\\n"
           "build_flags = -I " + checkout + "/lib/HomeAssistant\\n' > platformio.ini;"
           "printf '#include <cstdio>\\n#include \"HomeAssistantSettings.h\"\\nint main() { puts(FIRMWARE_VERSION); }\\n' > src/main.cpp");
}

void tearDown() {
    output("rm -rf " + folder);
}

void test_a_build_shows_the_version_from_git() {
    // Given a checkout, and a worktree at another commit
    const std::string first = commit(project);
    const std::string worktree = addWorktree();
    const std::string second = commit(worktree);

    // When each is built, then it shows its own commit
    TEST_ASSERT_EQUAL_STRING(first.c_str(), builtVersion(project).c_str());
    TEST_ASSERT_EQUAL_STRING(second.c_str(), builtVersion(worktree).c_str());

    // And a change that is not committed shows
    output("echo >> " + project + "/src/main.cpp");
    TEST_ASSERT_EQUAL_STRING((first + "-dirty").c_str(), builtVersion(project).c_str());
}

void test_a_build_without_a_version_shows_unknown() {
    // Given a project without a repository of its own, in a folder that has one
    commit(folder);

    // When it is built, then it does not show the version of something else
    TEST_ASSERT_EQUAL_STRING("unknown", builtVersion(project).c_str());

    // And a build where git does not work succeeds too
    commit(project);
    output("mkdir " + folder + "/bin; printf '#!/bin/sh\\nexit 127\\n' > " + folder + "/bin/git; chmod +x " + folder + "/bin/git");
    TEST_ASSERT_EQUAL_STRING("unknown", builtVersion(project, "PATH=\"" + folder + "/bin:$PATH\"").c_str());
}

void test_a_build_can_set_the_version() {
    // Given a checkout
    commit(project);

    // When a build sets the version, then it wins
    TEST_ASSERT_EQUAL_STRING("v2.0-rc1", builtVersion(project, "FIRMWARE_VERSION=v2.0-rc1").c_str());

    // And characters that mean something to a shell or a compiler do not break the build
    TEST_ASSERT_EQUAL_STRING("2__x___HOME_id___", builtVersion(project, "FIRMWARE_VERSION='2 \"x\" $HOME`id`\\%'").c_str());
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_a_build_shows_the_version_from_git);
    RUN_TEST(test_a_build_without_a_version_shows_unknown);
    RUN_TEST(test_a_build_can_set_the_version);
    return UNITY_END();
}
