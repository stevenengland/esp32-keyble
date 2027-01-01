#ifndef SYSLOG_END_OF_STREAM_H
#define SYSLOG_END_OF_STREAM_H

#include <errno.h>

// True when the connection was reset, judged after recv() has reached the end of the stream.
// lwIP then holds ENOTCONN as the socket's error, and hands out a stored error before it looks
// at the connection. So it is read once to clear it, and the next read shows a reset.
// `takeError` reads the socket's error (SO_ERROR), which also clears it.
template <typename TakeError>
bool wasResetAfterEndOfStream(TakeError takeError) {
    takeError();
    const int error = takeError();
    return error != 0 && error != ENOTCONN; // ENOTCONN: the connection is just closed
}

#endif // SYSLOG_END_OF_STREAM_H
