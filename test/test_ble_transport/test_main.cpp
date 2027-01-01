#include <string>
#include <unity.h>
#include "LogCapture.h"
#include "eQ3.h"
// The board's transport on a stand-in for the NimBLE library (test/support/NimBLEDevice.h).
#include "../../lib/Esp32Ble/Esp32BleTransport.cpp"

namespace {
const std::string LOCK_ADDRESS = "00:1a:22:aa:bb:cc";
const std::string FRAGMENT(16, '\x01');

struct LinkEvents : BleTransportListener {
    int disconnects = 0;

    void onDeviceFound(const std::string &, int) override {}
    void onScanComplete(int) override {}
    void onConnected() override {}
    void onDisconnected() override { disconnects++; }
    void onNotify(const std::string &) override {}
};

// The transport with a link to the lock, before the lock channel is open.
struct ConnectedTransport {
    LogCapture log;
    LinkEvents events;
    Esp32BleTransport transport;
    NimBLEClient &client = NimBLEDevice::client();
    NimBLERemoteCharacteristic &characteristic = client.service.characteristic;

    ConnectedTransport() {
        client.whenDescriptorIsFound = nullptr;
        client.whenSubscribed = nullptr;
        characteristic.writes = 0;
        characteristic.subscribed = false;
        transport.setListener(&events);
        transport.connect(LOCK_ADDRESS);
    }
};
} // namespace

void setUp() {}

void tearDown() {}

void test_an_open_channel_is_subscribed_and_takes_messages() {
    // Given
    ConnectedTransport board;

    // When the channel is opened and a message is written
    const bool opened = board.transport.openLockChannel();
    board.transport.write(FRAGMENT);

    // Then
    TEST_ASSERT_TRUE(opened);
    TEST_ASSERT_TRUE(board.characteristic.subscribed);
    TEST_ASSERT_EQUAL(1, board.characteristic.writes);
    TEST_ASSERT_EQUAL(0, board.log.entries.size());
}

void test_a_link_lost_right_after_the_descriptor_was_found_fails_the_discovery() {
    // Given a lock that goes away before the worker task goes on with the descriptor
    ConnectedTransport board;
    board.client.whenDescriptorIsFound = [&] { board.client.loseLink(); };

    // When the channel is opened
    const bool opened = board.transport.openLockChannel();

    // Then it is not open, the loss was reported, and nothing is written any more
    TEST_ASSERT_FALSE(opened);
    TEST_ASSERT_FALSE(board.characteristic.subscribed);
    TEST_ASSERT_EQUAL(1, board.events.disconnects);
    TEST_ASSERT_EQUAL(1, board.log.count("event=discovery_failed reason=subscribe_failed"));
    board.transport.write(FRAGMENT);
    TEST_ASSERT_EQUAL(0, board.characteristic.writes);
}

void test_a_link_lost_right_after_the_subscription_fails_the_discovery() {
    // Given a lock that goes away when it has accepted the subscription
    ConnectedTransport board;
    board.client.whenSubscribed = [&] { board.client.loseLink(); };

    // When the channel is opened
    const bool opened = board.transport.openLockChannel();

    // Then it is not open
    TEST_ASSERT_FALSE(opened);
    TEST_ASSERT_EQUAL(1, board.log.count("event=discovery_failed reason=link_down"));
}

void test_nothing_is_written_over_a_lost_link_and_the_next_connection_needs_a_new_channel() {
    // Given an open channel whose link is lost
    ConnectedTransport board;
    TEST_ASSERT_TRUE(board.transport.openLockChannel());
    board.client.loseLink();

    // When a message is written, and again after a new connection without a discovery
    board.transport.write(FRAGMENT);
    board.transport.connect(LOCK_ADDRESS);
    board.transport.write(FRAGMENT);

    // Then neither goes out
    TEST_ASSERT_EQUAL(0, board.characteristic.writes);
    TEST_ASSERT_EQUAL(2, board.log.count("event=write_failed reason=no_lock_channel"));

    // And a new discovery opens the channel again
    TEST_ASSERT_TRUE(board.transport.openLockChannel());
    board.transport.write(FRAGMENT);
    TEST_ASSERT_EQUAL(1, board.characteristic.writes);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_an_open_channel_is_subscribed_and_takes_messages);
    RUN_TEST(test_a_link_lost_right_after_the_descriptor_was_found_fails_the_discovery);
    RUN_TEST(test_a_link_lost_right_after_the_subscription_fails_the_discovery);
    RUN_TEST(test_nothing_is_written_over_a_lost_link_and_the_next_connection_needs_a_new_channel);
    return UNITY_END();
}
