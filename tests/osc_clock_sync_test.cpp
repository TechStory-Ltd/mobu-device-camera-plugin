/**	\file	osc_clock_sync_test.cpp
*	Copyright (c) 2026 TechStory Ltd
*	MIT License, see the LICENSE file in the repository root
*
*	Standalone test for osc_clock_sync.h and the clock-sync messages of osc_camera_decoder.h (no MotionBuilder SDK needed).
*	The golden bytes of the ping are the ones the app and the Blender add-on check.
*	Build target: device_oscCamera_clock_test (excluded from the default build), the exit code is the number of failed checks.
*/

#include "osc_camera_decoder.h"
#include "osc_clock_sync.h"

#include <cstdio>
#include <string>
#include <vector>

static int g_failures = 0;

#define CHECK(cond) \
	do { if (!(cond)) { ++g_failures; std::printf("FAILED %s:%d  %s\n", __FILE__, __LINE__, #cond); } } while (0)

using namespace OSCCamera;
using Bytes = std::vector<uint8_t>;

static const int64_t ms = 1000000LL;

static void PutString(Bytes& b, const std::string& s)
{
	b.insert(b.end(), s.begin(), s.end());
	b.push_back(0);
	while (b.size() % 4 != 0) { b.push_back(0); }
}

static void PutInt(Bytes& b, uint64_t v, int bytes)
{
	for (int shift = 8 * (bytes - 1); shift >= 0; shift -= 8) { b.push_back(static_cast<uint8_t>(v >> shift)); }
}

static Bytes MakePing(int32_t seq, int64_t t1, int32_t version = 1)
{
	Bytes b;
	PutString(b, "/livetracker/time/ping");
	PutString(b, ",iih");
	PutInt(b, static_cast<uint32_t>(version), 4);
	PutInt(b, static_cast<uint32_t>(seq), 4);
	PutInt(b, static_cast<uint64_t>(t1), 8);
	return b;
}

static Bytes MakeAck(int32_t seq, int64_t t1, int64_t t2, int64_t t3, int64_t t4, int32_t version = 1)
{
	Bytes b;
	PutString(b, "/livetracker/time/ack");
	PutString(b, ",iihhhh");
	PutInt(b, static_cast<uint32_t>(version), 4);
	PutInt(b, static_cast<uint32_t>(seq), 4);
	for (int64_t t : { t1, t2, t3, t4 }) { PutInt(b, static_cast<uint64_t>(t), 8); }
	return b;
}

// a copy of exactly the length given, so a read past the end is caught by the sanitizer and the debug heap
static EMessageType DecodeExact(const Bytes& b, size_t length, DecodedMessage& m)
{
	const Bytes copy(b.begin(), b.begin() + length);
	return Decode(copy.data(), copy.size(), m);
}

static void TestMessages()
{
	// the golden bytes of the app: seq 7, t1 = 1e9
	const uint8_t golden[] = {
		0x2f, 0x6c, 0x69, 0x76, 0x65, 0x74, 0x72, 0x61, 0x63, 0x6b, 0x65, 0x72, 0x2f, 0x74, 0x69, 0x6d, 0x65, 0x2f, 0x70, 0x69, 0x6e, 0x67, 0, 0,
		0x2c, 0x69, 0x69, 0x68, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 7, 0, 0, 0, 0, 0x3b, 0x9a, 0xca, 0 };
	DecodedMessage m;
	CHECK(Decode(golden, sizeof(golden), m) == EMessageType::TimePing);
	CHECK(m.timePing.seq == 7 && m.timePing.t1 == 1000000000LL);
	CHECK(MakePing(7, 1000000000LL) == Bytes(golden, golden + sizeof(golden)));

	const int64_t big = 0x0123456789ABCDEFLL;
	const Bytes ack = MakeAck(9, big, big + 1, big + 2, big + 3);
	CHECK(ack.size() == 72);
	CHECK(DecodeExact(ack, ack.size(), m) == EMessageType::TimeAck);
	CHECK(m.timeAck.seq == 9 && m.timeAck.t1 == big && m.timeAck.t2 == big + 1 && m.timeAck.t3 == big + 2 && m.timeAck.t4 == big + 3);

	// another version is not ours to read
	const Bytes ping2 = MakePing(7, 1, 2);
	const Bytes ack2 = MakeAck(7, 1, 2, 3, 4, 2);
	CHECK(DecodeExact(ping2, ping2.size(), m) == EMessageType::Unknown);
	CHECK(DecodeExact(ack2, ack2.size(), m) == EMessageType::Unknown);

	// every truncation is rejected
	const Bytes ping = MakePing(7, 123);
	for (size_t i = 0; i < ping.size(); ++i) { CHECK(DecodeExact(ping, i, m) == EMessageType::Unknown); }
	for (size_t i = 0; i < ack.size(); ++i) { CHECK(DecodeExact(ack, i, m) == EMessageType::Unknown); }
}

static void TestPong()
{
	Bytes expected;
	PutString(expected, "/livetracker/time/pong");
	PutString(expected, ",iihhhi");
	PutInt(expected, 1, 4);
	PutInt(expected, 3, 4);
	PutInt(expected, 10, 8);
	PutInt(expected, 0x0123456789ABCDEFULL, 8);
	PutInt(expected, 25, 8);
	PutInt(expected, 4200, 4);
	CHECK(expected.size() == 68);
	CHECK(EncodeTimePong(3, 10, 0x0123456789ABCDEFLL, 25, 4200) == expected);

	const Bytes none = EncodeTimePong(3, 10, 20, 25, -1);
	for (size_t i = none.size() - 4; i < none.size(); ++i) { CHECK(none[i] == 0xFF); }
}

static void TestOffset()
{
	ClockSync sync;
	CHECK(!sync.IsSynced());

	// our clock = the phone's + 5 s; 3 ms each way, 1 ms to answer; then a slower exchange that must not win
	int64_t t1 = 1000 * ms;
	CHECK(sync.AddAck(t1, t1 + 5003 * ms, t1 + 5004 * ms, t1 + 7 * ms, 0));
	CHECK(sync.IsSynced() && sync.GetOffset() == 5000 * ms && sync.GetUncertainty() == 3 * ms);
	t1 += 1000 * ms;
	CHECK(sync.AddAck(t1, t1 + 5020 * ms, t1 + 5021 * ms, t1 + 31 * ms, 1000 * ms));
	CHECK(sync.GetOffset() == 5000 * ms);

	// out of the window the good one is forgotten
	t1 += 20000 * ms;
	CHECK(sync.AddAck(t1, t1 + 5010 * ms, t1 + 5010 * ms, t1 + 20 * ms, 21000 * ms));
	CHECK(sync.GetUncertainty() == 10 * ms);

	// the phone restarted: its clock starts again, the old offset is dropped at once
	CHECK(sync.AddAck(0, 900000 * ms, 900000 * ms, 30 * ms, 21500 * ms));
	CHECK(sync.GetOffset() == 900000 * ms - 15 * ms);
}

static void TestImpossibleTimes()
{
	ClockSync sync;
	CHECK(!sync.AddAck(100, 50, 40, 200, 0));		// the pong left before the ping came
	CHECK(!sync.AddAck(200, 50, 60, 100, 0));		// the pong arrived before the ping left
	CHECK(!sync.AddAck(0, 0, 100, 50, 0));			// longer here than the whole round trip
	CHECK(!sync.AddAck(INT64_MIN, 0, 0, INT64_MAX, 0));
	CHECK(!sync.AddAck(0, INT64_MIN, INT64_MAX, 1, 0));
	CHECK(!sync.IsSynced());
}

static void TestLatency()
{
	int64_t latency = 0;
	ClockSync sync;
	sync.AddPose(0, 10 * ms);						// before the sync: nothing
	CHECK(!sync.GetLatency(10 * ms, latency));
	CHECK(LatencyMicros(&sync, 10 * ms) == -1 && LatencyMicros(nullptr, 0) == -1);

	sync.AddAck(0, 5000 * ms, 5000 * ms, 0, 0);
	const int64_t delays[] = { 40, 42, 90, 41, 43 };
	for (int i = 0; i < 5; ++i) { sync.AddPose(i * 20 * ms, (5000 + i * 20 + delays[i]) * ms); }
	CHECK(sync.GetLatency(5200 * ms, latency) && latency == 42 * ms);	// the median, not the late one
	CHECK(LatencyMicros(&sync, 5200 * ms) == 42000);

	CHECK(!sync.GetLatency(9000 * ms, latency));	// the poses stopped
	sync.ResetLatency();
	CHECK(!sync.GetLatency(5200 * ms, latency) && sync.IsSynced());
}

static void TestRepeatsCountOnce()
{
	// a 30 Hz sensor streamed at 60 Hz: every pose arrives 40 ms after its capture, and again 17 ms later
	ClockSync sync;
	sync.AddAck(0, 0, 0, 0, 0);
	int64_t now = 0;
	for (int i = 0; i < 60; ++i)
	{
		const int64_t capture = i * 33 * ms;
		sync.AddPose(capture, capture + 40 * ms);
		now = capture + 57 * ms;
		sync.AddPose(capture, now);
	}
	int64_t latency = 0;
	CHECK(sync.GetLatency(now, latency) && latency == 40 * ms);
}

static void TestBetterOffsetCorrectsThePoses()
{
	ClockSync sync;
	int64_t latency = 0;
	sync.AddAck(0, 90 * ms, 90 * ms, 100 * ms, 100 * ms);	// slow on the way out: the offset comes out 40 ms, it is 0
	for (int i = 0; i < 10; ++i) { sync.AddPose(i * 30 * ms, (i * 30 + 10) * ms); }
	CHECK(!sync.GetLatency(300 * ms, latency));				// -30 ms cannot be: nothing is said yet
	sync.AddAck(300 * ms, 302 * ms, 302 * ms, 304 * ms, 304 * ms);
	CHECK(sync.GetLatency(304 * ms, latency) && latency == 10 * ms);
}

int main()
{
	TestMessages();
	TestPong();
	TestOffset();
	TestImpossibleTimes();
	TestLatency();
	TestRepeatsCountOnce();
	TestBetterOffsetCorrectsThePoses();

	std::printf(g_failures == 0 ? "all clock sync tests passed\n" : "%d check(s) failed\n", g_failures);
	return g_failures;
}
