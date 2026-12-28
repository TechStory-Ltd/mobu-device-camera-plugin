#pragma once

/**	\file	osc_clock_sync.h
*	Copyright (c) 2026 TechStory Ltd
*	MIT License, see the LICENSE file in the repository root
*
* The clock sync with the phone (NTP's arithmetic over three short messages):
*  - the phone pings about once a second, the device answers with a pong, the phone acknowledges it with all the four times;
*  - from the acknowledgements the offset of the phone's clock, so the latency of a pose - from the sensor on the phone to its arrival
*    here - can be measured. The device tells it to the phone in the next pong.
* Header-only, no SDK and no platform dependencies, the caller passes the times: it can be unit tested standalone.
*/

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <deque>
#include <vector>

namespace OSCCamera
{
	constexpr const char* kAddressTimePong = "/livetracker/time/pong";
	constexpr const char* kTagsTimePong = ",iihhhi";
	constexpr int32_t kTimeSyncVersion = 1;

	/// /livetracker/time/pong ,iihhhi: version seq t1 t2 t3 latencyMicros
	/// \param pSeq				of the ping
	/// \param pT1				of the ping: when it left, on the clock of the phone
	/// \param pT2				when the ping arrived, on our clock
	/// \param pT3				when the pong leaves, on our clock
	/// \param pLatencyMicros	the latency measured here, -1 for none
	inline std::vector<uint8_t> EncodeTimePong(const int32_t pSeq, const int64_t pT1, const int64_t pT2, const int64_t pT3, const int32_t pLatencyMicros)
	{
		std::vector<uint8_t> lOut;
		lOut.reserve(68);

		auto lPutString = [&lOut](const char* pText)
		{
			lOut.insert(lOut.end(), pText, pText + std::strlen(pText) + 1);
			lOut.resize((lOut.size() + 3) & ~static_cast<size_t>(3), 0);
		};
		auto lPut = [&lOut](const uint64_t pValue, const int pBytes)
		{
			for (int lShift = 8 * (pBytes - 1); lShift >= 0; lShift -= 8)
			{
				lOut.push_back(static_cast<uint8_t>(pValue >> lShift));
			}
		};

		lPutString(kAddressTimePong);
		lPutString(kTagsTimePong);
		lPut(static_cast<uint32_t>(kTimeSyncVersion), 4);
		lPut(static_cast<uint32_t>(pSeq), 4);
		lPut(static_cast<uint64_t>(pT1), 8);
		lPut(static_cast<uint64_t>(pT2), 8);
		lPut(static_cast<uint64_t>(pT3), 8);
		lPut(static_cast<uint32_t>(pLatencyMicros), 4);
		return lOut;
	}

	/// The clock of one phone against ours, and the latency of its poses. One per phone: every phone has a clock of its own.
	class ClockSync
	{
	public:
		static constexpr int64_t kExchangeWindow = 10000000000LL;	//!< ns, the exchange with the shortest round trip of this long is used
		static constexpr int64_t kLatencyWindow = 2000000000LL;		//!< ns, the latency is the median of the poses of this long
		static constexpr int64_t kRestartJump = 10000000000LL;		//!< ns, an offset that jumps by more: the phone has restarted
		static constexpr size_t kMaxExchanges = 64;					//!< one a second is expected, a flood must not grow the memory
		static constexpr size_t kMaxPoses = 512;

		void Reset()
		{
			mExchanges.clear();
			mSynced = false;
			mOffset = 0;
			mRoundTrip = 0;
			ResetLatency();
		}

		/// Forget the poses and keep the clock: another camera is listened to from now on.
		void ResetLatency()
		{
			mPoses.clear();
			mHasCapture = false;
		}

		/// The four times of an exchange: t1 and t4 on the clock of the phone, t2 and t3 on ours.
		/// \return false when they cannot be right, nothing changes then
		bool AddAck(const int64_t pT1, const int64_t pT2, const int64_t pT3, const int64_t pT4, const int64_t pNow)
		{
			// times that no clock shows would overflow the arithmetic below
			if (!Plausible(pT1) || !Plausible(pT2) || !Plausible(pT3) || !Plausible(pT4) || pT4 < pT1 || pT3 < pT2)
			{
				return false;
			}
			const int64_t lRoundTrip = (pT4 - pT1) - (pT3 - pT2);
			if (lRoundTrip < 0)
			{
				return false;
			}
			const int64_t lOffset = ((pT2 - pT1) + (pT3 - pT4)) / 2;

			if (mSynced && (lOffset - mOffset > kRestartJump || mOffset - lOffset > kRestartJump))
			{
				Reset();
			}

			mExchanges.push_back(Exchange{ pNow, lRoundTrip, lOffset });
			while (mExchanges.size() > kMaxExchanges || mExchanges.front().time < pNow - kExchangeWindow)
			{
				mExchanges.pop_front();
			}

			const Exchange& lBest = *std::min_element(mExchanges.begin(), mExchanges.end(),
				[](const Exchange& a, const Exchange& b) { return a.roundTrip < b.roundTrip; });
			mSynced = true;
			mOffset = lBest.offset;
			mRoundTrip = lBest.roundTrip;
			return true;
		}

		/// A pose has arrived. The phone sends its newest sample again when the stream outruns its sensor: only the first arrival counts.
		void AddPose(const int64_t pCapture, const int64_t pArrival)
		{
			if (!mSynced || !Plausible(pCapture) || (mHasCapture && pCapture == mLastCapture))
			{
				return;
			}
			mHasCapture = true;
			mLastCapture = pCapture;

			// the offset is taken off when the latency is read: a better one may be known by then
			mPoses.push_back(Arrival{ pArrival, pArrival - pCapture });
			while (mPoses.size() > kMaxPoses || mPoses.front().time < pArrival - kLatencyWindow)
			{
				mPoses.pop_front();
			}
		}

		/// \param pLatency	ns, the median latency of the poses of the last kLatencyWindow
		/// \return false before the clocks are synced, when no pose came lately, and while the latency comes out negative: no pose arrives
		///  before it was captured, so the offset is still a poor one
		bool GetLatency(const int64_t pNow, int64_t& pLatency) const
		{
			if (!mSynced)
			{
				return false;
			}
			std::vector<int64_t> lValues;
			lValues.reserve(mPoses.size());
			for (const Arrival& lPose : mPoses)
			{
				if (lPose.time >= pNow - kLatencyWindow)
				{
					lValues.push_back(lPose.delay);
				}
			}
			if (lValues.empty())
			{
				return false;
			}
			std::nth_element(lValues.begin(), lValues.begin() + lValues.size() / 2, lValues.end());
			const int64_t lLatency = lValues[lValues.size() / 2] - mOffset;
			if (lLatency < 0)
			{
				return false;
			}
			pLatency = lLatency;
			return true;
		}

		bool	IsSynced() const		{ return mSynced; }
		int64_t	GetOffset() const		{ return mOffset; }				//!< ns, takes a time of the phone to our clock
		int64_t	GetUncertainty() const	{ return mRoundTrip / 2; }		//!< ns, how far off the offset can be

	private:
		struct Exchange
		{
			int64_t time;
			int64_t roundTrip;
			int64_t offset;
		};

		struct Arrival
		{
			int64_t time;
			int64_t delay;		//!< arrival on our clock - capture on the clock of the phone
		};

		static bool Plausible(const int64_t pTime)
		{
			constexpr int64_t kLimit = INT64_MAX / 4;	// 73 years
			return pTime > -kLimit && pTime < kLimit;
		}

		std::deque<Exchange>	mExchanges;
		std::deque<Arrival>		mPoses;
		bool					mSynced{ false };
		int64_t					mOffset{ 0 };
		int64_t					mRoundTrip{ 0 };
		bool					mHasCapture{ false };
		int64_t					mLastCapture{ 0 };
	};

	/// \return the latency for a pong: microseconds, -1 for none
	inline int32_t LatencyMicros(const ClockSync* pSync, const int64_t pNow)
	{
		int64_t lLatency = 0;
		if (pSync == nullptr || !pSync->GetLatency(pNow, lLatency))
		{
			return -1;
		}
		return static_cast<int32_t>(std::min<int64_t>(lLatency / 1000, INT32_MAX));
	}
}
