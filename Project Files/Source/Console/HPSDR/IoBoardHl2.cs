/*
*
* Copyright (C) 2025 Reid Campbell, MI0BOT, mi0bot@trom.uk 
* This program is free software; you can redistribute it and/or modify
* it under the terms of the GNU General Public License as published by
* the Free Software Foundation; either version 2 of the License, or
* (at your option) any later version.
*
* This program is distributed in the hope that it will be useful,
* but WITHOUT ANY WARRANTY; without even the implied warranty of
* MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
* GNU General Public License for more details.
*
* You should have received a copy of the GNU General Public License
* along with this program; if not, write to the Free Software
* Foundation, Inc., 59 Temple Place, Suite 330, Boston, MA  02111-1307  USA
*/

// This module contains code to support the I/O Board used in the Hermes Lite 2 
// 
// 

using System;
using System.Diagnostics;
using System.Threading;
using System.Threading.Tasks;
using Microsoft.Win32;

namespace Thetis
{
    // Every request that expects a reply is owned by the token its start call returns,
    // so replies can never be consumed by another caller (e.g. the Setup form).
    public interface II2CTransport
    {
        int ReadStart(int bus, int address, int control, out uint token);
        int WriteStart(int bus, int address, int control, int data, out uint token);
        int Write(int bus, int address, int control, int data);
        int Poll(uint token, byte[] readData);
        void Cancel(uint token);
    }

    internal sealed class NetworkIOI2CTransport : II2CTransport
    {
        public int ReadStart(int bus, int address, int control, out uint token)
        {
            return NetworkIO.I2CReadStart(bus, address, control, out token);
        }

        public int WriteStart(int bus, int address, int control, int data, out uint token)
        {
            return NetworkIO.I2CWriteStart(bus, address, control, data, out token);
        }

        public int Write(int bus, int address, int control, int data)
        {
            return NetworkIO.I2CWrite(bus, address, control, data);
        }

        public int Poll(uint token, byte[] readData)
        {
            return NetworkIO.I2CReadPoll(token, readData);
        }

        public void Cancel(uint token)
        {
            NetworkIO.I2CReadCancel(token);
        }
    }

    /// <summary>
    /// Summary description for I/O Board
    /// </summary>
    public class IOBoard
    {
        public enum Registers
        {
            HardwareVersion     = -1,
            REG_TX_FREQ_BYTE4   = 0,
            REG_TX_FREQ_BYTE3   = 1,
            REG_TX_FREQ_BYTE2   = 2,
            REG_TX_FREQ_BYTE1   = 3,
            REG_TX_FREQ_BYTE0   = 4,
            REG_CONTROL         = 5,
            REG_INPUT_PINS      = 6,
            REG_ANTENNA_TUNER   = 7,
            REG_FAULT           = 8,
            REG_FIRMWARE_MAJOR  = 9,
            REG_FIRMWARE_MINOR  = 10,
            REG_RF_INPUTS       = 11,
            REG_FAN_SPEED       = 12,
            REG_FCODE_RX1       = 13,
            REG_FCODE_RX2       = 14,
            REG_FCODE_RX3       = 15,
            REG_FCODE_RX4       = 16,
            REG_FCODE_RX5       = 17,
            REG_FCODE_RX6       = 18,
            REG_FCODE_RX7       = 19,
            REG_FCODE_RX8       = 20,
            REG_FCODE_RX9       = 21,
            REG_FCODE_RX10      = 22,
            REG_FCODE_RX11      = 23,
            REG_FCODE_RX12      = 24,
            REG_ADC0_MSB        = 25,
            REG_ADC0_LSB        = 26,
            REG_ADC1_MSB        = 27,
            REG_ADC1_LSB        = 28,
            REG_ADC2_MSB        = 29,
            REG_ADC2_LSB        = 30,
            REG_ANTENNA         = 31,
            REG_OP_MODE         = 32,

            REG_STATUS          = 167,
            REG_IN_PINS         = 168,
            REG_OUT_PINS        = 169,
            GPIO_DIRECT_BASE    = 170
        }

        public enum HardwareVersion
        {
            Version_1 = 0x01,
        }

        public enum FrequencyUpdateStatus
        {
            UpToDate = 0,
            Updated = 1,
            Pending = 2,
            Failed = 3
        }

        public struct FrequencyUpdateCounters
        {
            public long RejectedWrites;
            public long AckTimeouts;
            public long BusyErrors;
            public long Retries;
            public long Failures;
        }

        private enum ByteWriteOutcome
        {
            Acknowledged = 0,
            Rejected = 1,
            BusyError = 2,
            AckTimeout = 3
        }

        public const int DefaultAckTimeoutMs = 50;
        public const int DefaultMaxFrequencyRetries = 5;
        public const int DefaultMaxRetriesPerCall = 1;

        private const int DefaultRetryBackoffMs = 2;
        private const int PollIntervalMs = 1;
        private const int IoBoardBus = 1;
        private const int IoBoardAddress = 0x1d;
        private const int HardwareVersionAddress = 0x41;
        private const byte UpperFrequencyBytesMask = 0x0f;
        private const byte AllFrequencyBytesMask = 0x1f;

        private static readonly Registers[] TxFreqRegisters = new Registers[]
        {
            Registers.REG_TX_FREQ_BYTE4,
            Registers.REG_TX_FREQ_BYTE3,
            Registers.REG_TX_FREQ_BYTE2,
            Registers.REG_TX_FREQ_BYTE1,
            Registers.REG_TX_FREQ_BYTE0
        };

        private static readonly Stopwatch MonotonicClock = Stopwatch.StartNew();

        private static IOBoard theSingleton = null;
        private static Console console;
        public byte hardwareVersion { set; get; } = 0;

        private readonly II2CTransport transport;
        private readonly int ackTimeoutMs;
        private readonly int maxFrequencyRetries;
        private readonly int maxRetriesPerCall;
        private readonly int retryBackoffMs;
        private readonly Action<int> syncDelayAction;
        private readonly Func<int, Task> asyncDelayAction;
        private readonly Func<long> clockMs;

        private readonly object freqStateLock = new object();
        private readonly SemaphoreSlim freqOpLock = new SemaphoreSlim(1, 1);

        private byte[] registers = new byte[256];   // Guarded by freqStateLock

        private readonly object readLock = new object();
        private int lastReadRequest = 0;
        private uint activeReadToken = 0;

        private long currentFreq = 0;
        private bool hasConfirmedFreq = false;
        private long pendingFreq = 0;
        private bool hasPendingFrequency = false;
        private byte pendingConfirmedMask = 0;
        private int pendingRetriesUsed = 0;
        private bool frequencyUpdateFailed = false;
        private bool failureNotificationPending = false;
        private FrequencyUpdateStatus lastFrequencyUpdateStatus = FrequencyUpdateStatus.UpToDate;
        private long frequencyEpoch = 0;

        private long rejectedWriteCount = 0;
        private long ackTimeoutCount = 0;
        private long busyErrorCount = 0;
        private long retryCount = 0;
        private long frequencyUpdateFailureCount = 0;

        public long RejectedWriteCount { get { return Interlocked.Read(ref rejectedWriteCount); } }
        public long AckTimeoutCount { get { return Interlocked.Read(ref ackTimeoutCount); } }
        public long BusyErrorCount { get { return Interlocked.Read(ref busyErrorCount); } }
        public long RetryCount { get { return Interlocked.Read(ref retryCount); } }
        public long FrequencyUpdateFailureCount { get { return Interlocked.Read(ref frequencyUpdateFailureCount); } }

        public bool HasPendingFrequency
        {
            get { lock (freqStateLock) { return hasPendingFrequency; } }
        }

        public bool FrequencyUpdateFailed
        {
            get { lock (freqStateLock) { return frequencyUpdateFailed; } }
        }

        public bool HasConfirmedFrequency
        {
            get { lock (freqStateLock) { return hasConfirmedFreq; } }
        }

        public long ConfirmedFrequency
        {
            get { lock (freqStateLock) { return currentFreq; } }
        }

        public FrequencyUpdateStatus LastFrequencyUpdateStatus
        {
            get { lock (freqStateLock) { return lastFrequencyUpdateStatus; } }
        }

        public static IOBoard getIOBoard(Console c)
        {
            lock (typeof(IOBoard))
            {
                if (theSingleton == null)
                {
                    theSingleton = new IOBoard();
                }
                console = c;
            }
            return theSingleton;
        }

        public static IOBoard getIOBoard()
        {
            lock (typeof(IOBoard))
            {
                if (theSingleton == null)
                {
                    theSingleton = new IOBoard();
                }
            }
            return theSingleton;
        }

        private IOBoard()
            : this(new NetworkIOI2CTransport())
        {
        }

        internal IOBoard(
            II2CTransport transport,
            int ackTimeoutMs = DefaultAckTimeoutMs,
            int maxFrequencyRetries = DefaultMaxFrequencyRetries,
            int maxRetriesPerCall = DefaultMaxRetriesPerCall,
            int retryBackoffMs = DefaultRetryBackoffMs,
            Action<int> syncDelayAction = null,
            Func<int, Task> asyncDelayAction = null,
            Func<long> clockMs = null)
        {
            this.transport = transport ?? new NetworkIOI2CTransport();
            this.ackTimeoutMs = Math.Max(0, ackTimeoutMs);
            this.maxFrequencyRetries = Math.Max(0, maxFrequencyRetries);
            this.maxRetriesPerCall = Math.Max(0, maxRetriesPerCall);
            this.retryBackoffMs = Math.Max(0, retryBackoffMs);
            this.syncDelayAction = syncDelayAction != null ? syncDelayAction : new Action<int>(Thread.Sleep);
            this.asyncDelayAction = asyncDelayAction != null ? asyncDelayAction : new Func<int, Task>(DefaultAsyncDelay);
            this.clockMs = clockMs != null ? clockMs : new Func<long>(DefaultClockMs);

            for (int i = 0; i < 256; i++)
            {
                registers[i] = 0;
            }
        }

        private static Task DefaultAsyncDelay(int ms)
        {
            return Task.Delay(ms);
        }

        private static long DefaultClockMs()
        {
            return MonotonicClock.ElapsedMilliseconds;
        }

        public FrequencyUpdateCounters GetFrequencyCounters()
        {
            FrequencyUpdateCounters counters;
            counters.RejectedWrites = RejectedWriteCount;
            counters.AckTimeouts = AckTimeoutCount;
            counters.BusyErrors = BusyErrorCount;
            counters.Retries = RetryCount;
            counters.Failures = FrequencyUpdateFailureCount;
            return counters;
        }

        public void ResetFrequencyCounters()
        {
            Interlocked.Exchange(ref rejectedWriteCount, 0);
            Interlocked.Exchange(ref ackTimeoutCount, 0);
            Interlocked.Exchange(ref busyErrorCount, 0);
            Interlocked.Exchange(ref retryCount, 0);
            Interlocked.Exchange(ref frequencyUpdateFailureCount, 0);
        }

        public bool ConsumeFrequencyFailureNotification()
        {
            lock (freqStateLock)
            {
                if (!failureNotificationPending)
                {
                    return false;
                }
                failureNotificationPending = false;
                return true;
            }
        }

        public void resetFrequencyState()
        {
            lock (freqStateLock)
            {
                frequencyEpoch++;
                currentFreq = 0;
                hasConfirmedFreq = false;
                pendingFreq = 0;
                hasPendingFrequency = false;
                pendingConfirmedMask = 0;
                pendingRetriesUsed = 0;
                frequencyUpdateFailed = false;
                failureNotificationPending = false;
                lastFrequencyUpdateStatus = FrequencyUpdateStatus.UpToDate;
            }
        }

        public int readRequest(Registers readRequest)
        {
            lock (readLock)
            {
                if (activeReadToken != 0)
                    return -1;

                uint token;
                int returnCode;

                if (readRequest == Registers.HardwareVersion)
                {
                    returnCode = transport.ReadStart(IoBoardBus, HardwareVersionAddress, 0, out token); // Hardware version is stored at a different address in register 0
                }
                else
                {
                    returnCode = transport.ReadStart(IoBoardBus, IoBoardAddress, (int)readRequest, out token);
                }

                if (returnCode == 0 && token != 0)
                {
                    activeReadToken = token;
                    lastReadRequest = (int)readRequest;
                    return 0;
                }

                return (returnCode == 0) ? -1 : returnCode;
            }
        }

        public int readResponse()
        {
            byte[] read_data = new byte[4];
            uint token;
            int requestReg;

            lock (readLock)
            {
                token = activeReadToken;
                requestReg = lastReadRequest;
            }

            if (token == 0)
                return -1;

            int returnCode = transport.Poll(token, read_data);

            if (returnCode == 1)
                return returnCode;  // Still pending, keep ownership

            lock (readLock)
            {
                if (activeReadToken == token)
                {
                    activeReadToken = 0;

                    if (returnCode == 0)
                    {
                        if (requestReg == (int)Registers.HardwareVersion)
                        {
                            hardwareVersion = read_data[3];
                            hardwareVersion &= 0x0f; // We are only interested in the first nibble - the upper nibble can change
                        }
                        else if (requestReg >= 0 && requestReg + 3 < registers.Length)
                        {
                            lock (freqStateLock)
                            {
                                registers[requestReg + 0] = read_data[3];
                                registers[requestReg + 1] = read_data[2];
                                registers[requestReg + 2] = read_data[1];
                                registers[requestReg + 3] = read_data[0];
                            }
                        }
                    }
                }
            }

            return returnCode;
        }

        public void cancelRead()
        {
            uint token;

            lock (readLock)
            {
                token = activeReadToken;
                activeReadToken = 0;
            }

            if (token != 0)
            {
                transport.Cancel(token);
            }
        }

        public byte readRegister(Registers readRequest)
        {
            lock (freqStateLock)
            {
                return registers[(int)readRequest];
            }
        }

        public int writeRequest(Registers writeRequest, byte writeData)
        {
            int status = transport.Write(IoBoardBus, IoBoardAddress, (int)writeRequest, writeData);
            if (status == 0)
            {
                lock (freqStateLock)
                {
                    registers[(int)writeRequest] = writeData;
                }

                if (writeRequest == Registers.REG_CONTROL && writeData == 1)
                {
                    resetFrequencyState();
                }
            }
            else
            {
                Interlocked.Increment(ref rejectedWriteCount);
            }

            return status;
        }

        private static void ExtractFrequencyBytes(long frequency, byte[] targetBytes)
        {
            targetBytes[0] = (byte)(frequency >> 32);
            targetBytes[1] = (byte)(frequency >> 24);
            targetBytes[2] = (byte)(frequency >> 16);
            targetBytes[3] = (byte)(frequency >> 8);
            targetBytes[4] = (byte)(frequency);
        }

        private void BeginFrequencyCall(long frequency, out bool shouldProceed, out bool immediateResult, out long epoch)
        {
            lock (freqStateLock)
            {
                epoch = frequencyEpoch;

                if (hasConfirmedFreq && currentFreq == frequency)
                {
                    lastFrequencyUpdateStatus = FrequencyUpdateStatus.UpToDate;
                    shouldProceed = false;
                    immediateResult = true;
                    return;
                }

                if (frequencyUpdateFailed && pendingFreq == frequency)
                {
                    lastFrequencyUpdateStatus = FrequencyUpdateStatus.Failed;
                    shouldProceed = false;
                    immediateResult = false;
                    return;
                }

                if (hasPendingFrequency && pendingFreq == frequency)
                {
                    if (pendingRetriesUsed >= maxFrequencyRetries)
                    {
                        MarkFrequencyFailedLocked(frequency);
                        shouldProceed = false;
                        immediateResult = false;
                        return;
                    }

                    pendingRetriesUsed++;
                    Interlocked.Increment(ref retryCount);
                }
                else
                {
                    // Starting a new target invalidates confirmed state until all 5 bytes are acknowledged
                    hasConfirmedFreq = false;
                    pendingFreq = frequency;
                    hasPendingFrequency = true;
                    pendingConfirmedMask = 0;
                    pendingRetriesUsed = 0;
                    frequencyUpdateFailed = false;
                    failureNotificationPending = false;
                }

                shouldProceed = true;
                immediateResult = false;
            }
        }

        private bool IsByteAlreadyConfirmed(long epoch, int byteIndex, out bool epochValid)
        {
            lock (freqStateLock)
            {
                if (frequencyEpoch != epoch)
                {
                    epochValid = false;
                    return false;
                }
                epochValid = true;
                return (pendingConfirmedMask & (1 << byteIndex)) != 0;
            }
        }

        private bool AreUpperBytesConfirmed(long epoch)
        {
            lock (freqStateLock)
            {
                return frequencyEpoch == epoch && (pendingConfirmedMask & UpperFrequencyBytesMask) == UpperFrequencyBytesMask;
            }
        }

        private bool RecordByteConfirmed(long epoch, int byteIndex, byte value)
        {
            lock (freqStateLock)
            {
                if (frequencyEpoch != epoch)
                {
                    return false;
                }
                pendingConfirmedMask |= (byte)(1 << byteIndex);
                registers[(int)TxFreqRegisters[byteIndex]] = value;
                return true;
            }
        }

        private void HandleByteFailure(long epoch, long frequency, ref int retriesThisCall, out bool shouldRetryByte)
        {
            lock (freqStateLock)
            {
                if (frequencyEpoch != epoch)
                {
                    shouldRetryByte = false;
                    return;
                }

                if (pendingRetriesUsed >= maxFrequencyRetries)
                {
                    MarkFrequencyFailedLocked(frequency);
                    shouldRetryByte = false;
                    return;
                }

                if (retriesThisCall < maxRetriesPerCall)
                {
                    retriesThisCall++;
                    pendingRetriesUsed++;
                    Interlocked.Increment(ref retryCount);
                    shouldRetryByte = true;
                    return;
                }

                hasPendingFrequency = true;
                lastFrequencyUpdateStatus = FrequencyUpdateStatus.Pending;
                shouldRetryByte = false;
            }
        }

        private void MarkFrequencyFailedLocked(long frequency)
        {
            hasConfirmedFreq = false;
            hasPendingFrequency = false;
            frequencyUpdateFailed = true;
            failureNotificationPending = true;
            lastFrequencyUpdateStatus = FrequencyUpdateStatus.Failed;
            Interlocked.Increment(ref frequencyUpdateFailureCount);

            Debug.WriteLine(
                "HL2 I/O Board: TX frequency update failed for " + frequency +
                " Hz (confirmedMask=0x" + pendingConfirmedMask.ToString("X2") +
                ", rejectedWrites=" + RejectedWriteCount +
                ", ackTimeouts=" + AckTimeoutCount +
                ", busyErrors=" + BusyErrorCount +
                ", retries=" + RetryCount + ")");
        }

        private bool CompleteFrequencyUpdate(long epoch, long frequency)
        {
            lock (freqStateLock)
            {
                if (frequencyEpoch != epoch || pendingConfirmedMask != AllFrequencyBytesMask)
                {
                    return false;
                }

                currentFreq = frequency;
                hasConfirmedFreq = true;
                hasPendingFrequency = false;
                pendingRetriesUsed = 0;
                frequencyUpdateFailed = false;
                failureNotificationPending = false;
                lastFrequencyUpdateStatus = FrequencyUpdateStatus.Updated;
                return true;
            }
        }

        private ByteWriteOutcome TryWriteFrequencyByteSync(Registers register, byte value)
        {
            uint token;
            if (0 != transport.WriteStart(IoBoardBus, IoBoardAddress, (int)register, value, out token))
            {
                Interlocked.Increment(ref rejectedWriteCount);
                return ByteWriteOutcome.Rejected;
            }

            byte[] response = new byte[4];
            long startMs = clockMs();
            while (true)
            {
                int status = transport.Poll(token, response);
                if (status == 0)
                {
                    return ByteWriteOutcome.Acknowledged;
                }
                if (status < 0)
                {
                    Interlocked.Increment(ref busyErrorCount);
                    return ByteWriteOutcome.BusyError;
                }

                if ((clockMs() - startMs) >= ackTimeoutMs)
                {
                    transport.Cancel(token);
                    Interlocked.Increment(ref ackTimeoutCount);
                    return ByteWriteOutcome.AckTimeout;
                }

                syncDelayAction(PollIntervalMs);
            }
        }

        private async Task<ByteWriteOutcome> TryWriteFrequencyByteAsync(Registers register, byte value)
        {
            uint token;
            if (0 != transport.WriteStart(IoBoardBus, IoBoardAddress, (int)register, value, out token))
            {
                Interlocked.Increment(ref rejectedWriteCount);
                return ByteWriteOutcome.Rejected;
            }

            byte[] response = new byte[4];
            long startMs = clockMs();
            while (true)
            {
                int status = transport.Poll(token, response);
                if (status == 0)
                {
                    return ByteWriteOutcome.Acknowledged;
                }
                if (status < 0)
                {
                    Interlocked.Increment(ref busyErrorCount);
                    return ByteWriteOutcome.BusyError;
                }

                if ((clockMs() - startMs) >= ackTimeoutMs)
                {
                    transport.Cancel(token);
                    Interlocked.Increment(ref ackTimeoutCount);
                    return ByteWriteOutcome.AckTimeout;
                }

                await asyncDelayAction(PollIntervalMs).ConfigureAwait(false);
            }
        }

        public bool setFrequency(long frequency)
        {
            freqOpLock.Wait();
            try
            {
                bool shouldProceed;
                bool immediateResult;
                long epoch;
                BeginFrequencyCall(frequency, out shouldProceed, out immediateResult, out epoch);
                if (!shouldProceed)
                {
                    return immediateResult;
                }

                byte[] targetBytes = new byte[TxFreqRegisters.Length];
                ExtractFrequencyBytes(frequency, targetBytes);

                int retriesThisCall = 0;

                // Write frequency on bus 2 at address 0x1d into the five registers (BYTE4..BYTE0).
                // REG_TX_FREQ_BYTE0 latches the new frequency on the I/O board and is only written
                // after BYTE4..BYTE1 have been acknowledged.
                for (int i = 0; i < TxFreqRegisters.Length; i++)
                {
                    bool epochValid;
                    if (IsByteAlreadyConfirmed(epoch, i, out epochValid))
                    {
                        continue;
                    }
                    if (!epochValid)
                    {
                        return false;
                    }

                    if (i == 4 && !AreUpperBytesConfirmed(epoch))
                    {
                        return false;
                    }

                    while (true)
                    {
                        ByteWriteOutcome outcome = TryWriteFrequencyByteSync(TxFreqRegisters[i], targetBytes[i]);
                        if (outcome == ByteWriteOutcome.Acknowledged)
                        {
                            if (!RecordByteConfirmed(epoch, i, targetBytes[i]))
                            {
                                return false;
                            }
                            break;
                        }

                        bool shouldRetryByte;
                        HandleByteFailure(epoch, frequency, ref retriesThisCall, out shouldRetryByte);
                        if (!shouldRetryByte)
                        {
                            return false;
                        }

                        if ((outcome == ByteWriteOutcome.Rejected || outcome == ByteWriteOutcome.BusyError) && retryBackoffMs > 0)
                        {
                            syncDelayAction(retryBackoffMs);
                        }
                    }
                }

                return CompleteFrequencyUpdate(epoch, frequency);
            }
            finally
            {
                freqOpLock.Release();
            }
        }

        public async Task<bool> setFrequencyAsync(long frequency)
        {
            await freqOpLock.WaitAsync().ConfigureAwait(false);
            try
            {
                bool shouldProceed;
                bool immediateResult;
                long epoch;
                BeginFrequencyCall(frequency, out shouldProceed, out immediateResult, out epoch);
                if (!shouldProceed)
                {
                    return immediateResult;
                }

                byte[] targetBytes = new byte[TxFreqRegisters.Length];
                ExtractFrequencyBytes(frequency, targetBytes);

                int retriesThisCall = 0;

                // Write frequency on bus 2 at address 0x1d into the five registers (BYTE4..BYTE0).
                // REG_TX_FREQ_BYTE0 latches the new frequency on the I/O board and is only written
                // after BYTE4..BYTE1 have been acknowledged.
                for (int i = 0; i < TxFreqRegisters.Length; i++)
                {
                    bool epochValid;
                    if (IsByteAlreadyConfirmed(epoch, i, out epochValid))
                    {
                        continue;
                    }
                    if (!epochValid)
                    {
                        return false;
                    }

                    if (i == 4 && !AreUpperBytesConfirmed(epoch))
                    {
                        return false;
                    }

                    while (true)
                    {
                        ByteWriteOutcome outcome = await TryWriteFrequencyByteAsync(TxFreqRegisters[i], targetBytes[i]).ConfigureAwait(false);
                        if (outcome == ByteWriteOutcome.Acknowledged)
                        {
                            if (!RecordByteConfirmed(epoch, i, targetBytes[i]))
                            {
                                return false;
                            }
                            break;
                        }

                        bool shouldRetryByte;
                        HandleByteFailure(epoch, frequency, ref retriesThisCall, out shouldRetryByte);
                        if (!shouldRetryByte)
                        {
                            return false;
                        }

                        if ((outcome == ByteWriteOutcome.Rejected || outcome == ByteWriteOutcome.BusyError) && retryBackoffMs > 0)
                        {
                            await asyncDelayAction(retryBackoffMs).ConfigureAwait(false);
                        }
                    }
                }

                return CompleteFrequencyUpdate(epoch, frequency);
            }
            finally
            {
                freqOpLock.Release();
            }
        }
    }
}
