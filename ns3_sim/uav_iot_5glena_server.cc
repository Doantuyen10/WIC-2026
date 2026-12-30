#include "ns3/antenna-module.h"
#include "ns3/applications-module.h"
#include "ns3/buildings-module.h"
#include "ns3/core-module.h"
#include "ns3/internet-module.h"
#include "ns3/mobility-module.h"
#include "ns3/network-module.h"
#include "ns3/nr-module.h"
#include "ns3/point-to-point-module.h"
#include "ns3/propagation-module.h"
#include "ns3/spectrum-module.h"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <sstream>
#include <string>
#include <vector>

using namespace ns3;

namespace {

constexpr int kMaxCapUsers = 80;
constexpr double kAreaSizeM = 5000.0;
constexpr double kScaleXy = 25.0;
constexpr double kVehicleX = -400.0;
constexpr double kVehicleY = -400.0;
constexpr double kVehicleMastH = 25.0;
constexpr double kUeHeightM = 1.5;
constexpr double kFgStickyMaxDistM = 1600.0;
constexpr double kFgHysteresisM = 350.0;

// 5G NR 3GPP TR 38.901 UMa + Al-Hourani Dense Urban + TR 36.777 UMa-AV constants
constexpr double kTxPowerDbmBase = 36.020599913279625;
constexpr double kAlphaLosDb = 38.88;
constexpr double kAlphaNlosDb = 24.42;
constexpr double kBetaLos = 22.0;
constexpr double kBetaNlos = 39.08;
constexpr double kUrbanClutterLossDb = 4.0;
constexpr double kEnvEta = 12.08;
constexpr double kEnvVarSigma = 0.11;
constexpr double kNoiseDbm = -101.0;
constexpr double kSnrThresholdDb = 5.0;
constexpr double kIabTxPowerDbm = 40.0;
constexpr double kIabBeamGainDb = 24.0;
constexpr double kIabBandwidthMhz = 40.0;

std::vector<uint64_t> g_txPackets(kMaxCapUsers, 0);
std::vector<uint64_t> g_rxPackets(kMaxCapUsers, 0);
std::vector<uint64_t> g_rxBytes(kMaxCapUsers, 0);
std::vector<double> g_delaySumMs(kMaxCapUsers, 0.0);
std::vector<double> g_lastDataSinrDb(kMaxCapUsers, -999.0);
std::vector<double> g_lastCtrlSinrDb(kMaxCapUsers, -999.0);
std::vector<uint64_t> g_dataSinrCount(kMaxCapUsers, 0);
std::vector<uint8_t> g_lastCqi(kMaxCapUsers, 0);
std::vector<uint8_t> g_lastMcs(kMaxCapUsers, 0);
std::vector<uint8_t> g_lastRi(kMaxCapUsers, 1);

// Per-slot reset timestamp & per-window PHY trace accumulators (prevents stale attribution on reassignment)
std::vector<Time> g_slotResetSimTime(kMaxCapUsers, Seconds(0.0));
std::vector<double> g_winDataSinrSumDb(kMaxCapUsers, 0.0);
std::vector<uint64_t> g_winDataSinrCnt(kMaxCapUsers, 0);
std::vector<double> g_winCtrlSinrSumDb(kMaxCapUsers, 0.0);
std::vector<uint64_t> g_winCtrlSinrCnt(kMaxCapUsers, 0);
std::vector<uint64_t> g_winCqiSum(kMaxCapUsers, 0);
std::vector<uint64_t> g_winCqiCnt(kMaxCapUsers, 0);
std::vector<uint64_t> g_winRiSum(kMaxCapUsers, 0);
std::vector<uint64_t> g_winRiCnt(kMaxCapUsers, 0);

void OnUeDataSinr(uint32_t ueIdx, uint16_t /*cellId*/, uint16_t /*rnti*/,
                  double sinrLinear, uint16_t /*bwpId*/) {
  if (ueIdx < kMaxCapUsers && sinrLinear > 0.0) {
    double db = 10.0 * std::log10(std::max(1e-6, sinrLinear));
    g_lastDataSinrDb[ueIdx] = db;
    g_dataSinrCount[ueIdx]++;
    g_winDataSinrSumDb[ueIdx] += db;
    g_winDataSinrCnt[ueIdx]++;
  }
}

void OnUeCtrlSinr(uint32_t ueIdx, uint16_t /*cellId*/, uint16_t /*rnti*/,
                  double sinrLinear, uint16_t /*bwpId*/) {
  if (ueIdx < kMaxCapUsers && sinrLinear > 0.0) {
    double db = 10.0 * std::log10(std::max(1e-6, sinrLinear));
    g_lastCtrlSinrDb[ueIdx] = db;
    g_winCtrlSinrSumDb[ueIdx] += db;
    g_winCtrlSinrCnt[ueIdx]++;
  }
}

void OnUeCqiFeedback(uint32_t ueIdx, uint16_t /*rnti*/, uint8_t cqi,
                     uint8_t mcs, uint8_t ri) {
  if (ueIdx < kMaxCapUsers) {
    g_lastCqi[ueIdx] = cqi;
    g_lastMcs[ueIdx] = mcs;
    if (ri > 0) g_lastRi[ueIdx] = ri;
    if (cqi > 0) {
      g_winCqiSum[ueIdx] += cqi;
      g_winCqiCnt[ueIdx]++;
    }
    if (ri > 0) {
      g_winRiSum[ueIdx] += ri;
      g_winRiCnt[ueIdx]++;
    }
  }
}

void Compute5gNrLinkMetrics(double snrDb, int &cqi, int &mcs,
                            const char *&modulation) {
  if (snrDb < 0.0) {
    cqi = 1; mcs = 0; modulation = "QPSK";
  } else if (snrDb < 4.0) {
    cqi = 3; mcs = 2; modulation = "QPSK";
  } else if (snrDb < 8.0) {
    cqi = 5; mcs = 5; modulation = "QPSK";
  } else if (snrDb < 12.0) {
    cqi = 7; mcs = 10; modulation = "16QAM";
  } else if (snrDb < 15.0) {
    cqi = 9; mcs = 14; modulation = "16QAM";
  } else if (snrDb < 18.0) {
    cqi = 10; mcs = 17; modulation = "64QAM";
  } else if (snrDb < 21.0) {
    cqi = 11; mcs = 19; modulation = "64QAM";
  } else if (snrDb < 24.0) {
    cqi = 12; mcs = 21; modulation = "64QAM";
  } else if (snrDb < 27.0) {
    cqi = 13; mcs = 23; modulation = "256QAM";
  } else if (snrDb < 30.0) {
    cqi = 14; mcs = 25; modulation = "256QAM";
  } else {
    cqi = 15; mcs = 27; modulation = "256QAM";
  }
}

double Compute3gppUmaAvLosProb(double d2d, double hBs, double hUt = kUeHeightM) {
  if (hBs > 30.0) {
    // 3GPP TR 36.777 Table B-1 (UMa-AV Aerial Vehicle, 22.5m < h_BS <= 100m)
    double hEff = std::clamp(hBs, 22.5, 100.0);
    double d1 = std::max(460.0 * std::log10(hEff) - 700.0, 18.0);
    double p1 = std::max(100.0, 4300.0 * std::log10(hEff) - 3800.0);
    if (d2d <= d1) return 1.0;
    return std::clamp(d1 / d2d + std::exp(-d2d / p1) * (1.0 - d1 / d2d), 0.0, 1.0);
  }
  // 3GPP TR 38.901 Table 7.4.2-1 (Terrestrial UMa, h_BS <= 25m ground vehicle)
  if (d2d <= 18.0) return 1.0;
  double c = (hUt <= 13.0) ? 0.0 : std::pow((hUt - 13.0) / 10.0, 1.5);
  double pLos = (18.0 / d2d + std::exp(-d2d / 63.0) * (1.0 - 18.0 / d2d)) *
                (1.0 + c * 1.25 * std::pow(d2d / 100.0, 3.0) * std::exp(-d2d / 150.0));
  return std::clamp(pLos, 0.0, 1.0);
}

double ComputeUmaBgSnrDb(double txPowerDbm, double bwMhz, double nfDb,
                          double gx, double gy, double gh, double ux, double uy,
                          double bfArrayGainDb = 0.0, double freqGhz = 3.5) {
  double dx = ux - gx;
  double dy = uy - gy;
  double d2d = std::hypot(dx, dy);
  double dh = std::max(1.0, gh - kUeHeightM);
  double d3d = std::max(1.0, std::sqrt(d2d * d2d + dh * dh));
  double pLos = Compute3gppUmaAvLosProb(d2d, gh, kUeHeightM);
  double hBsPrime = std::max(1.0, gh - 1.0);
  double hUtPrime = std::max(0.5, kUeHeightM - 1.0);
  double dBp = 4.0 * hBsPrime * hUtPrime * (freqGhz * 1.0e9) / 3.0e8;
  double alphaLos = 28.0 + 20.0 * std::log10(freqGhz);
  double alphaNlos = 13.54 + 20.0 * std::log10(freqGhz);
  double lLos = (d2d <= dBp)
                    ? (alphaLos + 22.0 * std::log10(d3d))
                    : (alphaLos + 40.0 * std::log10(d3d) -
                       9.0 * std::log10(dBp * dBp + dh * dh));
  double lNlos = std::max(lLos, alphaNlos + 39.08 * std::log10(d3d) + kUrbanClutterLossDb);
  double lAvg = pLos * lLos + (1.0 - pLos) * lNlos;
  double effBfGainDb = pLos * bfArrayGainDb + (1.0 - pLos) * (bfArrayGainDb * 0.55);
  double noiseDbm = -174.0 + 10.0 * std::log10(bwMhz * 1.0e6) + nfDb;
  return (txPowerDbm + effBfGainDb) - lAvg - noiseDbm;
}

double ComputeCoverageRadiusM(double txPowerDbm, double bwMhz, double nfDb,
                              double gh, double bfArrayGainDb, double freqGhz,
                              double snrThreshDb) {
  double lo = 10.0;
  double hi = 3500.0;
  if (ComputeUmaBgSnrDb(txPowerDbm, bwMhz, nfDb, 0.0, 0.0, gh, lo, 0.0, bfArrayGainDb, freqGhz) < snrThreshDb) {
    return 0.0;
  }
  for (int iter = 0; iter < 24; ++iter) {
    double mid = 0.5 * (lo + hi);
    double snr = ComputeUmaBgSnrDb(txPowerDbm, bwMhz, nfDb, 0.0, 0.0, gh, mid, 0.0, bfArrayGainDb, freqGhz);
    if (snr >= snrThreshDb) lo = mid;
    else hi = mid;
  }
  return lo;
}

class OnDemandUdpSender : public Application {
public:
  void Setup(uint32_t ueIdx, Address peerAddr, uint32_t pktSize, Time interval) {
    m_ueIdx = ueIdx;
    m_peerAddr = peerAddr;
    m_pktSize = pktSize;
    m_interval = interval;
  }

  void SetDemand(bool active, uint32_t pktSize = 0) {
    if (pktSize > 0) m_pktSize = pktSize;
    m_active = active;
    if (m_active && !m_timerScheduled && m_socket) {
      m_timerScheduled = true;
      Simulator::Schedule(MicroSeconds(20 + (m_ueIdx % 64) * 8),
                          &OnDemandUdpSender::SendTick, this);
    }
  }

private:
  void StartApplication() override {
    if (!m_socket) {
      m_socket = Socket::CreateSocket(GetNode(), UdpSocketFactory::GetTypeId());
      m_socket->Bind();
      m_socket->Connect(m_peerAddr);
    }
  }

  void StopApplication() override {
    m_active = false;
    m_timerScheduled = false;
    if (m_socket) {
      m_socket->Close();
      m_socket = nullptr;
    }
  }

  void SendTick() {
    if (!m_active || !m_socket) {
      m_timerScheduled = false;
      return;
    }
    Ptr<Packet> p = Create<Packet>(m_pktSize);
    SeqTsHeader seqTs;
    seqTs.SetSeq(m_seq++);
    p->AddHeader(seqTs);
    int sent = m_socket->Send(p);
    if (sent >= 0) {
      g_txPackets[m_ueIdx]++;
    }
    Simulator::Schedule(m_interval, &OnDemandUdpSender::SendTick, this);
  }

  uint32_t m_ueIdx = 0;
  Address m_peerAddr;
  uint32_t m_pktSize = 512;
  Time m_interval = MilliSeconds(2);
  Ptr<Socket> m_socket;
  uint32_t m_seq = 0;
  bool m_active = false;
  bool m_timerScheduled = false;
};

class OnDemandUdpSink : public Application {
public:
  void Setup(uint32_t ueIdx, uint16_t port) {
    m_ueIdx = ueIdx;
    m_port = port;
  }

private:
  void StartApplication() override {
    if (!m_socket) {
      m_socket = Socket::CreateSocket(GetNode(), UdpSocketFactory::GetTypeId());
      InetSocketAddress local = InetSocketAddress(Ipv4Address::GetAny(), m_port);
      m_socket->Bind(local);
      m_socket->SetRecvCallback(MakeCallback(&OnDemandUdpSink::HandleRead, this));
    }
  }

  void StopApplication() override {
    if (m_socket) {
      m_socket->SetRecvCallback(MakeNullCallback<void, Ptr<Socket>>());
      m_socket->Close();
      m_socket = nullptr;
    }
  }

  void HandleRead(Ptr<Socket> socket) {
    Ptr<Packet> packet;
    Address from;
    while ((packet = socket->RecvFrom(from))) {
      uint32_t bytes = packet->GetSize();
      double delayMs = 1.0;
      if (bytes >= 12) {
        SeqTsHeader seqTs;
        packet->RemoveHeader(seqTs);
        if (seqTs.GetTs() < g_slotResetSimTime[m_ueIdx]) {
          continue;
        }
        delayMs = std::max(0.05, (Simulator::Now() - seqTs.GetTs()).GetSeconds() * 1000.0);
      }
      g_rxPackets[m_ueIdx]++;
      g_rxBytes[m_ueIdx] += bytes;
      g_delaySumMs[m_ueIdx] += delayMs;
    }
  }

  uint32_t m_ueIdx = 0;
  uint16_t m_port = 5000;
  Ptr<Socket> m_socket;
};

std::vector<double> ExtractArray(const std::string &json, const std::string &key) {
  std::vector<double> out;
  std::string pat = "\"" + key + "\"";
  size_t pos = json.find(pat);
  if (pos == std::string::npos) return out;
  pos = json.find('[', pos + pat.size());
  if (pos == std::string::npos) return out;
  size_t end = json.find(']', pos + 1);
  if (end == std::string::npos) return out;
  std::string body = json.substr(pos + 1, end - pos - 1);
  for (char &c : body) {
    if (c == ',' || c == '\n' || c == '\r' || c == '\t') c = ' ';
  }
  std::istringstream iss(body);
  double val = 0.0;
  while (iss >> val) out.push_back(val);
  return out;
}

bool ExtractBool(const std::string &json, const std::string &key, bool defVal = false) {
  std::string pat = "\"" + key + "\"";
  size_t pos = json.find(pat);
  if (pos == std::string::npos) return defVal;
  pos = json.find(':', pos + pat.size());
  if (pos == std::string::npos) return defVal;
  std::string sub = json.substr(pos + 1, std::min(size_t(16), json.size() - (pos + 1)));
  if (sub.find("true") != std::string::npos || sub.find("1") != std::string::npos) return true;
  if (sub.find("false") != std::string::npos || sub.find("0") != std::string::npos) return false;
  return defVal;
}

int64_t ExtractInt(const std::string &json, const std::string &key, int64_t defVal = -1) {
  std::string pat = "\"" + key + "\"";
  size_t pos = json.find(pat);
  if (pos == std::string::npos) return defVal;
  pos = json.find(':', pos + pat.size());
  if (pos == std::string::npos) return defVal;
  pos++;
  while (pos < json.size() && (json[pos] == ' ' || json[pos] == '\t')) pos++;
  if (pos >= json.size()) return defVal;
  char *endPtr = nullptr;
  long long val = std::strtoll(json.c_str() + pos, &endPtr, 10);
  if (endPtr == json.c_str() + pos) return defVal;
  return static_cast<int64_t>(val);
}

} // namespace

namespace ns3 {

class ThreeGppUmaAvChannelConditionModel : public ThreeGppChannelConditionModel {
public:
  static TypeId GetTypeId() {
    static TypeId tid = TypeId("ns3::ThreeGppUmaAvChannelConditionModel")
                            .SetParent<ThreeGppChannelConditionModel>()
                            .SetGroupName("Propagation")
                            .AddConstructor<ThreeGppUmaAvChannelConditionModel>();
    return tid;
  }
  ThreeGppUmaAvChannelConditionModel() : ThreeGppChannelConditionModel() {}
  ~ThreeGppUmaAvChannelConditionModel() override = default;

private:
  double ComputePlos(Ptr<const MobilityModel> a,
                     Ptr<const MobilityModel> b) const override {
    double d2d = Calculate2dDistance(a->GetPosition(), b->GetPosition());
    double hBs = std::max(a->GetPosition().z, b->GetPosition().z);
    double hUt = std::min(a->GetPosition().z, b->GetPosition().z);
    return Compute3gppUmaAvLosProb(d2d, hBs, hUt);
  }
};

NS_OBJECT_ENSURE_REGISTERED(ThreeGppUmaAvChannelConditionModel);

} // namespace ns3

int main(int argc, char *argv[]) {
  uint16_t port = 9998;
  uint32_t windowMs = 20;
  uint16_t numerology = 0;
  uint32_t fgUsers = 8;
  uint32_t maxUsers = 80;
  double bgIoTAlpha = 1.5;
  double baseUeNfDb = 5.0;
  double txPowerDbm = -1.0;
  double bwMhz = 20.0;
  double freqGhz = 3.5;

  // Massive MIMO & 3D Beamforming parameters (enabled by default; pass --mimo=0 for SISO 1x1)
  bool enableMimo = true;
  uint32_t gnbRows = 2;
  uint32_t gnbCols = 4;
  uint32_t gnbHPorts = 2;
  uint32_t gnbVPorts = 1;
  bool gnbDualPol = true;
  uint32_t ueRows = 1;
  uint32_t ueCols = 2;
  uint32_t ueHPorts = 1;
  uint32_t ueVPorts = 1;
  bool ueDualPol = true;
  std::string beamformingMethod = "DirectPathBeamforming";
  std::string pmSearchMethod = "NrPmSearchFast";

  CommandLine cmd(__FILE__);
  cmd.AddValue("port", "UDP port for 5G-LENA full-stack co-simulation server", port);
  cmd.AddValue("window-ms", "Simulation step window (ms) per request", windowMs);
  cmd.AddValue("numerology", "5G NR numerology (0=15kHz, 1=30kHz)", numerology);
  cmd.AddValue("fg-users", "Full-stack 3GPP 5G-LENA foreground UE pool (Split-UE)", fgUsers);
  cmd.AddValue("max-users", "Maximum logical total users supported (up to 80)", maxUsers);
  cmd.AddValue("bg-iot-alpha", "Background Interference-over-Thermal (IoT) scaling factor", bgIoTAlpha);
  cmd.AddValue("base-ue-nf-db", "Baseline UE Noise Figure (dB)", baseUeNfDb);
  cmd.AddValue("tx-power-dbm", "gNB TxPower in dBm (-1 = auto: 36.02 dBm MIMO / 41.02 dBm SISO)", txPowerDbm);
  cmd.AddValue("bw-mhz", "Channel bandwidth in MHz", bwMhz);
  cmd.AddValue("freq-ghz", "Center carrier frequency in GHz", freqGhz);
  cmd.AddValue("mimo", "Enable Massive MIMO + 3D Beamforming (0=SISO 1x1, 1=Massive MIMO)", enableMimo);
  cmd.AddValue("gnb-rows", "gNB planar array rows (vertical elements)", gnbRows);
  cmd.AddValue("gnb-cols", "gNB planar array columns (horizontal elements)", gnbCols);
  cmd.AddValue("gnb-hports", "gNB horizontal CSI-RS ports (must divide gnb-cols)", gnbHPorts);
  cmd.AddValue("gnb-vports", "gNB vertical CSI-RS ports (must divide gnb-rows)", gnbVPorts);
  cmd.AddValue("gnb-dualpol", "Enable cross-polarized (dual-pol) gNB antenna array", gnbDualPol);
  cmd.AddValue("ue-rows", "UE planar array rows", ueRows);
  cmd.AddValue("ue-cols", "UE planar array columns", ueCols);
  cmd.AddValue("ue-hports", "UE horizontal antenna ports (must divide ue-cols)", ueHPorts);
  cmd.AddValue("ue-vports", "UE vertical antenna ports (must divide ue-rows)", ueVPorts);
  cmd.AddValue("ue-dualpol", "Enable cross-polarized (dual-pol) UE antenna array", ueDualPol);
  cmd.AddValue("beamforming", "Ideal beamforming method (DirectPathBeamforming, CellScanBeamforming, QuasiOmniDirectPathBeamforming)", beamformingMethod);
  cmd.AddValue("pm-search", "MIMO PMI search method (NrPmSearchFast, NrPmSearchFull, NrPmSearchIdeal)", pmSearchMethod);
  cmd.Parse(argc, argv);

  maxUsers = std::max<uint32_t>(1, std::min<uint32_t>(maxUsers, kMaxCapUsers));
  fgUsers = std::max<uint32_t>(1, std::min<uint32_t>(fgUsers, maxUsers));
  windowMs = std::max<uint32_t>(5, std::min<uint32_t>(windowMs, 200));

  if (txPowerDbm < 0.0) {
    txPowerDbm = enableMimo ? kTxPowerDbmBase : 41.02;
  }
  gnbRows = std::max<uint32_t>(1, gnbRows);
  gnbCols = std::max<uint32_t>(1, gnbCols);
  gnbHPorts = std::max<uint32_t>(1, gnbHPorts);
  gnbVPorts = std::max<uint32_t>(1, gnbVPorts);
  ueRows = std::max<uint32_t>(1, ueRows);
  ueCols = std::max<uint32_t>(1, ueCols);
  ueHPorts = std::max<uint32_t>(1, ueHPorts);
  ueVPorts = std::max<uint32_t>(1, ueVPorts);
  if (enableMimo) {
    if (gnbCols % gnbHPorts != 0) gnbHPorts = 1;
    if (gnbRows % gnbVPorts != 0) gnbVPorts = 1;
    if (ueCols % ueHPorts != 0) ueHPorts = 1;
    if (ueRows % ueVPorts != 0) ueVPorts = 1;
  }

  uint32_t gnbElems = enableMimo ? (gnbRows * gnbCols * (gnbDualPol ? 2 : 1)) : 1;
  uint32_t gnbPorts = enableMimo ? (gnbHPorts * gnbVPorts * (gnbDualPol ? 2 : 1)) : 1;
  uint32_t ueElems = enableMimo ? (ueRows * ueCols * (ueDualPol ? 2 : 1)) : 1;
  uint32_t uePorts = enableMimo ? (ueHPorts * ueVPorts * (ueDualPol ? 2 : 1)) : 1;
  uint8_t maxRank = enableMimo ? static_cast<uint8_t>(std::min<uint32_t>(4, std::min(gnbPorts, uePorts))) : 1;
  uint32_t gnbSubElems = enableMimo ? ((gnbRows / gnbVPorts) * (gnbCols / gnbHPorts)) : 1;
  uint32_t ueSubElems = enableMimo ? ((ueRows / ueVPorts) * (ueCols / ueHPorts)) : 1;
  double bfArrayGainDb = enableMimo
                             ? (10.0 * std::log10(static_cast<double>(gnbSubElems)) +
                                10.0 * std::log10(static_cast<double>(ueSubElems)))
                             : 0.0;
  std::string fullSearchCb = (gnbPorts > 2) ? "ns3::NrCbTypeOneSp" : "ns3::NrCbTwoPort";
  std::string gnbArrayLabel = enableMimo
                                  ? (std::to_string(gnbRows) + "x" + std::to_string(gnbCols) +
                                     (gnbDualPol ? "x2" : "x1"))
                                  : "1x1";
  std::string ueArrayLabel = enableMimo
                                 ? (std::to_string(ueRows) + "x" + std::to_string(ueCols) +
                                    (ueDualPol ? "x2" : "x1"))
                                 : "1x1";

  NodeContainer gnbNodes;
  gnbNodes.Create(1);
  NodeContainer ueNodes;
  ueNodes.Create(fgUsers);

  MobilityHelper mobility;
  mobility.SetMobilityModel("ns3::ConstantPositionMobilityModel");
  mobility.Install(gnbNodes);
  mobility.Install(ueNodes);

  Ptr<MobilityModel> gnbMob = gnbNodes.Get(0)->GetObject<MobilityModel>();
  gnbMob->SetPosition(Vector(-150.0, -150.0, 75.0));

  for (uint32_t k = 0; k < fgUsers; ++k) {
    double angle = (2.0 * M_PI * k) / fgUsers;
    double r = 150.0 + 100.0 * (k % 3);
    ueNodes.Get(k)->GetObject<MobilityModel>()->SetPosition(
        Vector(-150.0 + r * std::cos(angle), -150.0 + r * std::sin(angle), kUeHeightM));
  }

  Ptr<NrPointToPointEpcHelper> nrEpcHelper = CreateObject<NrPointToPointEpcHelper>();
  Ptr<IdealBeamformingHelper> beamformingHelper = CreateObject<IdealBeamformingHelper>();
  Ptr<NrHelper> nrHelper = CreateObject<NrHelper>();
  nrHelper->SetBeamformingHelper(beamformingHelper);
  nrHelper->SetEpcHelper(nrEpcHelper);

  nrHelper->SetSchedulerTypeId(NrMacSchedulerOfdmaPF::GetTypeId());
  nrHelper->SetUePhyAttribute("NoiseFigure", DoubleValue(baseUeNfDb));
  nrHelper->SetUePhyAttribute("EnableRlfDetection", BooleanValue(false));

  if (enableMimo) {
    NrHelper::MimoPmiParams mimoPmiParams;
    mimoPmiParams.pmSearchMethod = "ns3::" + pmSearchMethod;
    mimoPmiParams.fullSearchCb = fullSearchCb;
    mimoPmiParams.rankLimit = maxRank;
    mimoPmiParams.subbandSize = 16;
    nrHelper->SetupMimoPmi(mimoPmiParams);
    nrHelper->SetAttribute("CsiFeedbackFlags", UintegerValue(CQI_PDSCH_MIMO));
    nrHelper->SetUePhyAttribute("WbPmiUpdateInterval", TimeValue(MilliSeconds(windowMs)));
    nrHelper->SetUePhyAttribute("SbPmiUpdateInterval",
                                TimeValue(MilliSeconds(std::max<uint32_t>(4, windowMs / 2))));
  } else {
    nrHelper->SetAttribute("CsiFeedbackFlags", UintegerValue(CQI_PDSCH_SISO));
  }

  CcBwpCreator ccBwpCreator;
  CcBwpCreator::SimpleOperationBandConf bandConf(freqGhz * 1e9, bwMhz * 1e6, 1);
  OperationBandInfo band = ccBwpCreator.CreateOperationBandContiguousCc(bandConf);

  Ptr<NrChannelHelper> channelHelper = CreateObject<NrChannelHelper>();
  channelHelper->ConfigureFactories("UMa", "Default", "ThreeGpp");
  channelHelper->SetChannelConditionModelAttribute("UpdatePeriod", TimeValue(MilliSeconds(windowMs)));
  channelHelper->SetPathlossAttribute("ShadowingEnabled", BooleanValue(true));
  channelHelper->SetPathlossAttribute("EnforceParameterRanges", BooleanValue(false));
  channelHelper->AssignChannelsToBands({band});
  BandwidthPartInfoPtrVector allBwps = CcBwpCreator::GetAllBwps({band});

  Ptr<ThreeGppUmaAvChannelConditionModel> umaAvCond =
      CreateObject<ThreeGppUmaAvChannelConditionModel>();
  umaAvCond->SetAttribute("UpdatePeriod", TimeValue(MilliSeconds(windowMs)));
  for (auto &bwp : allBwps) {
    Ptr<SpectrumChannel> sc = bwp.get()->GetChannel();
    if (!sc) continue;
    if (Ptr<PropagationLossModel> plm = sc->GetPropagationLossModel()) {
      plm->SetAttributeFailSafe("ChannelConditionModel", PointerValue(umaAvCond));
    }
    if (Ptr<ThreeGppSpectrumPropagationLossModel> tgp =
            DynamicCast<ThreeGppSpectrumPropagationLossModel>(
                sc->GetPhasedArraySpectrumPropagationLossModel())) {
      if (Ptr<MatrixBasedChannelModel> chModel = tgp->GetChannelModel()) {
        chModel->SetAttributeFailSafe("ChannelConditionModel", PointerValue(umaAvCond));
      }
    }
  }

  beamformingHelper->SetAttribute("BeamformingMethod",
                                  TypeIdValue(TypeId::LookupByName("ns3::" + beamformingMethod)));
  beamformingHelper->SetAttribute("BeamformingPeriodicity", TimeValue(MilliSeconds(windowMs)));
  nrEpcHelper->SetAttribute("S1uLinkDelay", TimeValue(MilliSeconds(0)));

  if (enableMimo) {
    NrHelper::AntennaParams apGnb;
    apGnb.antennaElem = "ns3::IsotropicAntennaModel"; // 360-deg azimuth coverage around UAV
    apGnb.nAntRows = gnbRows;
    apGnb.nAntCols = gnbCols;
    apGnb.isDualPolarized = gnbDualPol;
    apGnb.nHorizPorts = gnbHPorts;
    apGnb.nVertPorts = gnbVPorts;
    apGnb.polSlantAngle = 0.0;
    nrHelper->SetupGnbAntennas(apGnb);

    NrHelper::AntennaParams apUe;
    apUe.antennaElem = "ns3::IsotropicAntennaModel";
    apUe.nAntRows = ueRows;
    apUe.nAntCols = ueCols;
    apUe.isDualPolarized = ueDualPol;
    apUe.nHorizPorts = ueHPorts;
    apUe.nVertPorts = ueVPorts;
    apUe.polSlantAngle = 0.0;
    nrHelper->SetupUeAntennas(apUe);
  } else {
    nrHelper->SetUeAntennaAttribute("NumRows", UintegerValue(1));
    nrHelper->SetUeAntennaAttribute("NumColumns", UintegerValue(1));
    nrHelper->SetUeAntennaAttribute("AntennaElement",
                                    PointerValue(CreateObject<IsotropicAntennaModel>()));
    nrHelper->SetGnbAntennaAttribute("NumRows", UintegerValue(1));
    nrHelper->SetGnbAntennaAttribute("NumColumns", UintegerValue(1));
    nrHelper->SetGnbAntennaAttribute("AntennaElement",
                                     PointerValue(CreateObject<IsotropicAntennaModel>()));
  }

  nrHelper->SetGnbBwpManagerAlgorithmAttribute("NGBR_LOW_LAT_EMBB", UintegerValue(0));
  nrHelper->SetGnbBwpManagerAlgorithmAttribute("GBR_CONV_VOICE", UintegerValue(0));

  NetDeviceContainer gnbNetDev = nrHelper->InstallGnbDevice(gnbNodes, allBwps);
  NetDeviceContainer ueNetDev = nrHelper->InstallUeDevice(ueNodes, allBwps);

  Ptr<NrGnbPhy> gnbPhy = NrHelper::GetGnbPhy(gnbNetDev.Get(0), 0);
  gnbPhy->SetAttribute("Numerology", UintegerValue(numerology));
  gnbPhy->SetAttribute("TxPower", DoubleValue(txPowerDbm));
  Ptr<NrMacSchedulerNs3> sched =
      DynamicCast<NrMacSchedulerNs3>(NrHelper::GetScheduler(gnbNetDev.Get(0), 0));

  auto [remoteHost, remoteHostIp] =
      nrEpcHelper->SetupRemoteHost("100Gb/s", 2500, Seconds(0.0));
  (void)remoteHostIp;

  InternetStackHelper internet;
  internet.Install(ueNodes);
  Ipv4InterfaceContainer ueIpIface = nrEpcHelper->AssignUeIpv4Address(ueNetDev);

  nrHelper->AttachToClosestGnb(ueNetDev, gnbNetDev);

  std::vector<Ptr<OnDemandUdpSender>> senders(fgUsers);
  uint16_t basePort = 5000;

  for (uint32_t k = 0; k < fgUsers; ++k) {
    uint16_t dlPort = static_cast<uint16_t>(basePort + k);

    Ptr<OnDemandUdpSink> sink = CreateObject<OnDemandUdpSink>();
    sink->Setup(k, dlPort);
    ueNodes.Get(k)->AddApplication(sink);
    sink->SetStartTime(Seconds(0.0));

    Ptr<OnDemandUdpSender> sender = CreateObject<OnDemandUdpSender>();
    uint32_t pktSize = (k % 5 == 0) ? 256 : 768;
    sender->Setup(k, addressUtils::ConvertToSocketAddress(ueIpIface.GetAddress(k), dlPort),
                  pktSize, MilliSeconds(2));
    remoteHost->AddApplication(sender);
    sender->SetStartTime(Seconds(0.0));
    senders[k] = sender;

    NrQosFlow flow((k % 5 == 0) ? NrQosFlow::NGBR_LOW_LAT_EMBB : NrQosFlow::GBR_CONV_VOICE);
    Ptr<NrQosRule> rule = Create<NrQosRule>();
    NrQosRule::PacketFilter dlpf;
    dlpf.localPortStart = dlPort;
    dlpf.localPortEnd = dlPort;
    rule->Add(dlpf);
    nrHelper->ActivateDedicatedQosFlow(ueNetDev.Get(k), flow, rule);

    Ptr<NrUePhy> uePhy = NrHelper::GetUePhy(ueNetDev.Get(k), 0);
    uePhy->TraceConnectWithoutContext("DlDataSinr", MakeBoundCallback(&OnUeDataSinr, k));
    uePhy->TraceConnectWithoutContext("DlCtrlSinr", MakeBoundCallback(&OnUeCtrlSinr, k));
    uePhy->TraceConnectWithoutContext("CqiFeedbackTrace", MakeBoundCallback(&OnUeCqiFeedback, k));
  }

  // Warm-up phase so RRC attach and initial channel/CSI settle
  for (uint32_t k = 0; k < fgUsers; ++k) {
    senders[k]->SetDemand(true);
  }
  Simulator::Stop(MilliSeconds(140));
  Simulator::Run();
  for (uint32_t k = 0; k < fgUsers; ++k) {
    senders[k]->SetDemand(false);
    g_dataSinrCount[k] = 0;
  }
  Simulator::Stop(MilliSeconds(20));
  Simulator::Run();

  uint32_t totalRbs = gnbPhy->GetRbNum();
  uint32_t rbPerRbg = std::max<uint32_t>(1, gnbPhy->GetNumRbPerRbg());
  uint32_t totalRbgs = std::max<uint32_t>(4, totalRbs / rbPerRbg);
  std::vector<bool> prevDlMask(totalRbgs, true);
  double prevUeNfDb = baseUeNfDb;

  int sockfd = socket(AF_INET, SOCK_DGRAM, 0);
  if (sockfd < 0) {
    std::cerr << "[ERROR] Failed to create UDP socket\n";
    return 1;
  }
  int reuse = 1;
  setsockopt(sockfd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));

  sockaddr_in srvAddr{};
  srvAddr.sin_family = AF_INET;
  srvAddr.sin_addr.s_addr = INADDR_ANY;
  srvAddr.sin_port = htons(port);
  if (bind(sockfd, reinterpret_cast<sockaddr *>(&srvAddr), sizeof(srvAddr)) < 0) {
    std::cerr << "[ERROR] Failed to bind 5G-LENA UDP port " << port << "\n";
    close(sockfd);
    return 1;
  }

  std::cout << "[5G-LENA] Split-UE NR Server Ready on UDP 0.0.0.0:" << port
            << " (UMa-AV/UMa TR36.777/38.901 " << freqGhz << " GHz, " << bwMhz << " MHz, mu=" << numerology
            << ", window=" << windowMs << " ms, FG=" << fgUsers << "/" << maxUsers
            << ", RBG=" << totalRbgs << "x" << rbPerRbg << "RB=" << totalRbs
            << ", MIMO=" << (enableMimo ? ("ON " + gnbArrayLabel + "(" + std::to_string(gnbElems) + "e/" +
                                           std::to_string(gnbPorts) + "p)x" + ueArrayLabel +
                                           "(" + std::to_string(ueElems) + "e/" + std::to_string(uePorts) +
                                           "p) Rank<=" + std::to_string(maxRank) + " BF=" + beamformingMethod +
                                           " CB=" + (gnbPorts > 2 ? "TypeOneSp" : "TwoPort") +
                                           " TxPwr=" + std::to_string(txPowerDbm).substr(0, 5) + "dBm")
                                        : "OFF (SISO 1x1)")
            << ")" << std::endl;

  char buf[65536];
  uint64_t stepCount = 0;
  std::vector<int32_t> prevFgLogicalIdx(fgUsers, -1);
  bool prevDirectVehicle = false;
  bool hasPrevStep = false;

  while (true) {
    sockaddr_in cliAddr{};
    socklen_t cliLen = sizeof(cliAddr);
    ssize_t n = recvfrom(sockfd, buf, sizeof(buf) - 1, 0,
                         reinterpret_cast<sockaddr *>(&cliAddr), &cliLen);
    if (n <= 0) continue;
    buf[n] = '\0';
    std::string req(buf, n);

    stepCount++;
    int64_t reqStepId = ExtractInt(req, "step_id", static_cast<int64_t>(stepCount));
    auto tTotal0 = std::chrono::steady_clock::now();

    std::vector<double> uavVec = ExtractArray(req, "uav");
    std::vector<double> userFlat = ExtractArray(req, "users");
    std::vector<double> demandVec = ExtractArray(req, "demands");
    bool directVehicle = ExtractBool(req, "direct_vehicle", false);

    double uavX = (uavVec.size() >= 1) ? std::clamp(uavVec[0], -1000.0, kAreaSizeM + 1000.0) : 2500.0;
    double uavY = (uavVec.size() >= 2) ? std::clamp(uavVec[1], -1000.0, kAreaSizeM + 1000.0) : 2500.0;
    double uavH = (uavVec.size() >= 3) ? std::clamp(uavVec[2], 10.0, 150.0) : 75.0;

    double gnbX = directVehicle ? kVehicleX : uavX;
    double gnbY = directVehicle ? kVehicleY : uavY;
    double gnbH = directVehicle ? kVehicleMastH : uavH;
    gnbMob->SetPosition(Vector(gnbX, gnbY, gnbH));

    uint32_t activeUsers = maxUsers;
    if (userFlat.size() >= 2) {
      activeUsers = std::min<uint32_t>(maxUsers, static_cast<uint32_t>(userFlat.size() / 2));
    }

    struct LogicalUser {
      uint32_t idx;
      double x;
      double y;
      int demand;
      bool isUrllc;
      double horizDist;
    };
    std::vector<LogicalUser> lUsers(activeUsers);
    std::vector<uint32_t> activeDemIndices;
    std::vector<uint32_t> idleIndices;

    for (uint32_t i = 0; i < activeUsers; ++i) {
      double ux = (userFlat.size() >= 2 * (i + 1)) ? std::clamp(userFlat[2 * i], 0.0, kAreaSizeM) : 1250.0;
      double uy = (userFlat.size() >= 2 * (i + 1)) ? std::clamp(userFlat[2 * i + 1], 0.0, kAreaSizeM) : 1250.0;
      int d = (i < demandVec.size()) ? ((demandVec[i] >= 0.5) ? 1 : 0) : 1;
      bool isU = (i % 5 == 0);
      double hd = std::hypot(ux - gnbX, uy - gnbY);
      lUsers[i] = {i, ux, uy, d, isU, hd};
      if (d == 1) activeDemIndices.push_back(i);
      else idleIndices.push_back(i);
    }

    // Prioritize focal foreground UEs (URLLC first, then closest) while preserving sticky FG slot mapping
    std::sort(activeDemIndices.begin(), activeDemIndices.end(),
              [&lUsers](uint32_t a, uint32_t b) {
                if (lUsers[a].isUrllc != lUsers[b].isUrllc) {
                  return lUsers[a].isUrllc > lUsers[b].isUrllc;
                }
                return lUsers[a].horizDist < lUsers[b].horizDist;
              });

    bool splitActive = (fgUsers < activeUsers);
    bool modeChanged = (hasPrevStep && directVehicle != prevDirectVehicle);
    std::vector<bool> isFgUser(activeUsers, false);
    std::vector<int32_t> fgLogicalIdx(fgUsers, -1);
    uint32_t fgStickyCount = 0;

    // Pass 1: Retain previously assigned demanding logical users with distance-hysteresis handover
    double minDemHorizDist = 1e9;
    for (uint32_t idx : activeDemIndices) {
      minDemHorizDist = std::min(minDemHorizDist, lUsers[idx].horizDist);
    }
    if (!modeChanged) {
      for (uint32_t k = 0; k < fgUsers; ++k) {
        if (prevFgLogicalIdx[k] >= 0) {
          uint32_t prevLi = static_cast<uint32_t>(prevFgLogicalIdx[k]);
          if (prevLi < activeUsers && lUsers[prevLi].demand == 1 && !isFgUser[prevLi]) {
            bool withinStickyZone = (lUsers[prevLi].horizDist <= kFgStickyMaxDistM) ||
                                    (lUsers[prevLi].horizDist <= minDemHorizDist + kFgHysteresisM);
            if (withinStickyZone) {
              fgLogicalIdx[k] = prevFgLogicalIdx[k];
              isFgUser[prevLi] = true;
              fgStickyCount++;
            }
          }
        }
      }
    }

    // Pass 2: Fill empty FG slots with highest-priority unassigned demanding users
    uint32_t nextEmptySlot = 0;
    for (uint32_t idx : activeDemIndices) {
      if (isFgUser[idx]) continue;
      while (nextEmptySlot < fgUsers && fgLogicalIdx[nextEmptySlot] >= 0) nextEmptySlot++;
      if (nextEmptySlot >= fgUsers) break;
      fgLogicalIdx[nextEmptySlot] = static_cast<int32_t>(idx);
      isFgUser[idx] = true;
      nextEmptySlot++;
    }

    // Pass 3: Keep previously assigned idle users in their same slot, then fill remaining from idleIndices
    if (!modeChanged) {
      for (uint32_t k = 0; k < fgUsers; ++k) {
        if (fgLogicalIdx[k] < 0 && prevFgLogicalIdx[k] >= 0) {
          uint32_t prevLi = static_cast<uint32_t>(prevFgLogicalIdx[k]);
          if (prevLi < activeUsers && !isFgUser[prevLi]) {
            fgLogicalIdx[k] = prevFgLogicalIdx[k];
            isFgUser[prevLi] = true;
          }
        }
      }
    }
    for (uint32_t idx : idleIndices) {
      if (isFgUser[idx]) continue;
      while (nextEmptySlot < fgUsers && fgLogicalIdx[nextEmptySlot] >= 0) nextEmptySlot++;
      if (nextEmptySlot >= fgUsers) break;
      fgLogicalIdx[nextEmptySlot] = static_cast<int32_t>(idx);
      isFgUser[idx] = true;
      nextEmptySlot++;
    }

    // Reset per-window accumulators; on slot reassignment/mode switch purge stale PHY/CQI/RI state
    std::vector<bool> slotReassigned(fgUsers, false);
    uint32_t fgReassignCount = 0;
    for (uint32_t k = 0; k < fgUsers; ++k) {
      g_winDataSinrSumDb[k] = 0.0;
      g_winDataSinrCnt[k] = 0;
      g_winCtrlSinrSumDb[k] = 0.0;
      g_winCtrlSinrCnt[k] = 0;
      g_winCqiSum[k] = 0;
      g_winCqiCnt[k] = 0;
      g_winRiSum[k] = 0;
      g_winRiCnt[k] = 0;

      bool changed = (!hasPrevStep) || modeChanged || (fgLogicalIdx[k] != prevFgLogicalIdx[k]);
      if (changed) {
        slotReassigned[k] = true;
        if (hasPrevStep) {
          fgReassignCount++;
        }
        g_slotResetSimTime[k] = Simulator::Now();
        g_lastDataSinrDb[k] = -999.0;
        g_lastCtrlSinrDb[k] = -999.0;
        g_dataSinrCount[k] = 0;
        g_lastCqi[k] = 0;
        g_lastMcs[k] = 0;
        g_lastRi[k] = 1;
      }
    }
    prevFgLogicalIdx = fgLogicalIdx;
    prevDirectVehicle = directVehicle;
    hasPrevStep = true;

    int fgDemandingCount = 0;
    double fgOfferedMbps = 0.0;
    for (uint32_t k = 0; k < fgUsers; ++k) {
      if (fgLogicalIdx[k] >= 0) {
        const auto &lu = lUsers[fgLogicalIdx[k]];
        ueNodes.Get(k)->GetObject<MobilityModel>()->SetPosition(Vector(lu.x, lu.y, kUeHeightM));
        uint32_t pktSz = lu.isUrllc ? 256 : 768;
        senders[k]->SetDemand(lu.demand == 1, pktSz);
        if (lu.demand == 1) {
          fgDemandingCount++;
          fgOfferedMbps += lu.isUrllc ? 1.024 : 3.072;
        }
      } else {
        ueNodes.Get(k)->GetObject<MobilityModel>()->SetPosition(Vector(kVehicleX, kVehicleY, kUeHeightM));
        senders[k]->SetDemand(false);
      }
    }

    // Background Aggregation Model: O(N_bg) channel + PRB occupancy + IoT interference injection
    struct BgEval {
      uint32_t logicalIdx;
      bool isUrllc;
      bool covered;
      double snrDb;
      double specEff;
      double offeredMbps;
    };
    struct UserOut {
      double snrDb = 0.0;
      int cqi = 1;
      const char *modulation = "QPSK";
      int served = 0;
      double bwMhz = 0.0;
      double rateMbps = 0.0;
      double delayMs = 45.0;
      int rank = 1;
      int fgSlot = -1;
      const char *fidelity = "BG";
      const char *metricSource = "BG_ANALYTICAL";
    };
    std::vector<UserOut> userOut(activeUsers);
    for (uint32_t k = 0; k < fgUsers; ++k) {
      if (fgLogicalIdx[k] >= 0) {
        userOut[static_cast<uint32_t>(fgLogicalIdx[k])].fgSlot = static_cast<int>(k);
      }
    }
    std::vector<BgEval> bgActiveEvals;
    uint32_t bgUsersCount = 0;
    int bgDemandingCount = 0;
    int bgActiveCoveredCount = 0;
    double bgOfferedMbps = 0.0;
    double bgSpecEffSum = 0.0;
    double sumDemandHorizDist = 0.0;
    double sumDemandLosProb = 0.0;
    int demandLosCount = 0;

    for (uint32_t i = 0; i < activeUsers; ++i) {
      if (lUsers[i].demand == 1) {
        sumDemandHorizDist += lUsers[i].horizDist;
        sumDemandLosProb += Compute3gppUmaAvLosProb(lUsers[i].horizDist, gnbH, kUeHeightM);
        demandLosCount++;
      }
      if (isFgUser[i]) {
        userOut[i].fidelity = "FG";
      } else {
        userOut[i].fidelity = "BG";
        double snrDb = ComputeUmaBgSnrDb(txPowerDbm, bwMhz, baseUeNfDb, gnbX, gnbY, gnbH,
                                         lUsers[i].x, lUsers[i].y, bfArrayGainDb, freqGhz);
        int cqi = 1, mcs = 0;
        const char *mod = "QPSK";
        double effSnrDb = snrDb;
        Compute5gNrLinkMetrics(effSnrDb, cqi, mcs, mod);
        userOut[i].snrDb = effSnrDb;
        userOut[i].cqi = cqi;
        userOut[i].modulation = mod;
      }
    }

    if (splitActive) {
      bgActiveEvals.reserve(activeUsers);
      for (uint32_t i = 0; i < activeUsers; ++i) {
        if (isFgUser[i]) continue;
        bgUsersCount++;
        if (lUsers[i].demand != 1) continue;
        bgDemandingCount++;
        double snrDb = userOut[i].snrDb;
        bool cov = (snrDb >= kSnrThresholdDb);
        double se = std::log2(1.0 + std::pow(10.0, std::max(-20.0, snrDb) / 10.0));
        double off = lUsers[i].isUrllc ? 1.024 : 3.072;
        bgActiveEvals.push_back({i, lUsers[i].isUrllc, cov, snrDb, se, off});
        if (cov) {
          bgActiveCoveredCount++;
          bgOfferedMbps += off;
          bgSpecEffSum += se;
        }
      }
    }

    double rhoBg = 0.0;
    uint32_t rbgOccBg = 0;
    double deltaNfDb = 0.0;
    if (splitActive && bgActiveCoveredCount > 0) {
      double avgBgSe = bgSpecEffSum / bgActiveCoveredCount;
      double estCellCapMbps = std::max(5.0, bwMhz * avgBgSe * 0.65);
      double totalOfferedMbps = std::max(1e-3, bgOfferedMbps + fgOfferedMbps);
      double fracBg = bgOfferedMbps / totalOfferedMbps;
      double loadFactor = std::min(1.0, totalOfferedMbps / estCellCapMbps);
      rhoBg = std::clamp(fracBg * (0.35 + 0.65 * loadFactor), 0.0, 0.85);
      rbgOccBg = std::min<uint32_t>(totalRbgs - 2,
                                    static_cast<uint32_t>(std::floor(rhoBg * totalRbgs)));
      deltaNfDb = 10.0 * std::log10(
          1.0 + bgIoTAlpha * rhoBg * (static_cast<double>(bgActiveCoveredCount) / 20.0));
    }

    // Apply native 5G-LENA MAC DL RBG notched bitmask (false = occupied by background load)
    std::vector<bool> dlMask(totalRbgs, true);
    if (rbgOccBg > 0 && sched) {
      uint32_t marked = 0;
      for (uint32_t m = 0; m < rbgOccBg && marked < rbgOccBg; ++m) {
        uint32_t idx = std::min<uint32_t>(totalRbgs - 1, (m * totalRbgs) / rbgOccBg);
        while (!dlMask[idx] && idx + 1 < totalRbgs) idx++;
        if (dlMask[idx]) {
          dlMask[idx] = false;
          marked++;
        }
      }
    }
    if (sched && dlMask != prevDlMask) {
      sched->SetDlNotchedRbgMask(dlMask);
      prevDlMask = dlMask;
    }

    // Apply native 5G-LENA PHY noise/interference rise on foreground UE PHYs
    double targetNfDb = baseUeNfDb + deltaNfDb;
    if (std::abs(targetNfDb - prevUeNfDb) > 0.01) {
      for (uint32_t k = 0; k < fgUsers; ++k) {
        NrHelper::GetUePhy(ueNetDev.Get(k), 0)->SetNoiseFigure(targetNfDb);
      }
      prevUeNfDb = targetNfDb;
    }

    double covRadius5dBM = ComputeCoverageRadiusM(txPowerDbm, bwMhz, targetNfDb, gnbH,
                                                  bfArrayGainDb, freqGhz, kSnrThresholdDb);
    double covRadius15dBM = ComputeCoverageRadiusM(txPowerDbm, bwMhz, targetNfDb, gnbH,
                                                   bfArrayGainDb, freqGhz, 15.0);

    auto tBg1 = std::chrono::steady_clock::now();
    double bgModelUs = std::chrono::duration<double, std::micro>(tBg1 - tTotal0).count();

    std::vector<uint64_t> prevTx(fgUsers), prevRx(fgUsers), prevBytes(fgUsers);
    std::vector<double> prevDelay(fgUsers);
    for (uint32_t k = 0; k < fgUsers; ++k) {
      prevTx[k] = g_txPackets[k];
      prevRx[k] = g_rxPackets[k];
      prevBytes[k] = g_rxBytes[k];
      prevDelay[k] = g_delaySumMs[k];
    }

    auto tSim0 = std::chrono::steady_clock::now();
    if (enableMimo) {
      beamformingHelper->Run();
    }
    Simulator::Stop(MilliSeconds(windowMs));
    Simulator::Run();
    auto tSim1 = std::chrono::steady_clock::now();
    double simRunMs = std::chrono::duration<double, std::milli>(tSim1 - tSim0).count();

    double windowSec = static_cast<double>(windowMs) * 1e-3;
    int fgServedCount = 0;
    int fgUrllcServed = 0;
    int fgEmbbServed = 0;
    uint64_t sumTxPkts = 0;
    uint64_t sumRxPkts = 0;
    double fgRateMbps = 0.0;
    double fgSumSnr = 0.0;
    double fgSumCqi = 0.0;
    double fgSumRank = 0.0;
    uint32_t fgRankCount = 0;
    double sumDelayAll = 0.0;
    uint64_t delayPktCount = 0;

    double fgServedWeightSum = 0.0;
    uint32_t fgMeasuredSnrCount = 0;
    for (uint32_t k = 0; k < fgUsers; ++k) {
      if (fgLogicalIdx[k] >= 0) {
        uint32_t li = static_cast<uint32_t>(fgLogicalIdx[k]);
        const auto &lu = lUsers[li];
        double snrDb = 0.0;
        bool measured = false;
        if (g_winDataSinrCnt[k] > 0) {
          snrDb = g_winDataSinrSumDb[k] / static_cast<double>(g_winDataSinrCnt[k]);
          measured = true;
        } else if (g_winCtrlSinrCnt[k] > 0) {
          snrDb = g_winCtrlSinrSumDb[k] / static_cast<double>(g_winCtrlSinrCnt[k]);
          measured = true;
        } else if (!slotReassigned[k] && g_lastDataSinrDb[k] > -200.0) {
          snrDb = g_lastDataSinrDb[k];
          measured = true;
        } else if (!slotReassigned[k] && g_lastCtrlSinrDb[k] > -200.0) {
          snrDb = g_lastCtrlSinrDb[k];
          measured = true;
        } else {
          snrDb = ComputeUmaBgSnrDb(txPowerDbm, bwMhz, targetNfDb, gnbX, gnbY, gnbH,
                                    lu.x, lu.y, bfArrayGainDb, freqGhz);
          measured = false;
        }
        if (measured) {
          fgMeasuredSnrCount++;
          userOut[li].metricSource = "5G_LENA_MEASURED";
        } else {
          userOut[li].metricSource = "5G_LENA_WARMUP";
        }
        int cqi = 1, mcs = 0;
        const char *mod = "QPSK";
        Compute5gNrLinkMetrics(snrDb, cqi, mcs, mod);
        if (g_winCqiCnt[k] > 0) {
          cqi = std::clamp<int>(
              static_cast<int>(std::lround(static_cast<double>(g_winCqiSum[k]) / g_winCqiCnt[k])),
              1, 15);
        } else if (!slotReassigned[k] && g_lastCqi[k] > 0) {
          cqi = static_cast<int>(g_lastCqi[k]);
        }
        int ri = 1;
        if (enableMimo) {
          if (g_winRiCnt[k] > 0) {
            ri = std::clamp<int>(
                static_cast<int>(std::lround(static_cast<double>(g_winRiSum[k]) / g_winRiCnt[k])),
                1, static_cast<int>(maxRank));
          } else if (!slotReassigned[k] && g_lastRi[k] > 0) {
            ri = std::clamp<int>(static_cast<int>(g_lastRi[k]), 1, static_cast<int>(maxRank));
          }
        }
        userOut[li].snrDb = snrDb;
        userOut[li].cqi = cqi;
        userOut[li].modulation = mod;
        userOut[li].rank = ri;
        if (lu.demand != 1) continue;
        fgSumRank += static_cast<double>(ri);
        fgRankCount++;

        uint64_t dTx = g_txPackets[k] - prevTx[k];
        uint64_t dRx = g_rxPackets[k] - prevRx[k];
        uint64_t dBytes = g_rxBytes[k] - prevBytes[k];
        double dDelay = g_delaySumMs[k] - prevDelay[k];
        sumTxPkts += dTx;
        sumRxPkts += dRx;

        double rMbps = (static_cast<double>(dBytes) * 8.0) / (windowSec * 1e6);
        fgRateMbps += rMbps;
        userOut[li].rateMbps = rMbps;

        if (dRx > 0) {
          fgServedCount++;
          fgServedWeightSum += lu.isUrllc ? 1.35 : 1.0;
          userOut[li].served = 1;
          userOut[li].delayMs = dDelay / static_cast<double>(dRx);
          fgSumSnr += snrDb;
          fgSumCqi += static_cast<double>(cqi);
          sumDelayAll += dDelay;
          delayPktCount += dRx;
          if (lu.isUrllc) fgUrllcServed++;
          else fgEmbbServed++;
        }
      }
    }

    double fgFreeBwMhz = bwMhz * (static_cast<double>(totalRbgs - rbgOccBg) / totalRbgs);
    if (fgServedWeightSum > 0.0) {
      for (uint32_t k = 0; k < fgUsers; ++k) {
        if (fgLogicalIdx[k] < 0) continue;
        uint32_t li = static_cast<uint32_t>(fgLogicalIdx[k]);
        if (userOut[li].served == 1) {
          double w = lUsers[li].isUrllc ? 1.35 : 1.0;
          userOut[li].bwMhz = fgFreeBwMhz * (w / fgServedWeightSum);
        }
      }
    }

    // Aggregate background metrics calibrated by actual foreground delivery & PRB budget
    int bgServedCount = 0;
    int bgUrllcServed = 0;
    int bgEmbbServed = 0;
    double bgRateMbps = 0.0;
    double bgSumSnr = 0.0;
    double bgSumCqi = 0.0;

    double bgAllocBwMhz = (splitActive && rbgOccBg > 0)
                              ? (bwMhz * (static_cast<double>(rbgOccBg) / totalRbgs))
                              : 0.0;
    if (splitActive && rbgOccBg > 0 && bgActiveCoveredCount > 0) {
      double bgPrbBwMhz = bgAllocBwMhz * 0.65;
      double weightSum = 0.0;
      for (const auto &be : bgActiveEvals) {
        if (be.covered) weightSum += be.isUrllc ? 1.35 : 1.0;
      }
      if (weightSum > 0.0) {
        for (const auto &be : bgActiveEvals) {
          double effSnrDb = be.snrDb - deltaNfDb;
          int bcqi = 1, bmcs = 0;
          const char *bmod = "QPSK";
          Compute5gNrLinkMetrics(effSnrDb, bcqi, bmcs, bmod);
          userOut[be.logicalIdx].snrDb = effSnrDb;
          userOut[be.logicalIdx].cqi = bcqi;
          userOut[be.logicalIdx].modulation = bmod;
          if (!be.covered) continue;
          double wRatio = (be.isUrllc ? 1.35 : 1.0) / weightSum;
          double bwShareMhz = bgPrbBwMhz * wRatio;
          double estRate = std::min(be.offeredMbps, bwShareMhz * be.specEff);
          if (estRate >= 0.12) {
            bgServedCount++;
            bgRateMbps += estRate;
            bgSumSnr += effSnrDb;
            bgSumCqi += static_cast<double>(bcqi);
            userOut[be.logicalIdx].served = 1;
            userOut[be.logicalIdx].bwMhz = bgAllocBwMhz * wRatio;
            userOut[be.logicalIdx].rateMbps = estRate;
            userOut[be.logicalIdx].delayMs = (delayPktCount > 0) ? (sumDelayAll / delayPktCount) : 12.0;
            if (be.isUrllc) bgUrllcServed++;
            else bgEmbbServed++;
          }
        }
      }
    }

    int totalDemanding = fgDemandingCount + bgDemandingCount;
    int totalServed = fgServedCount + bgServedCount;
    double totalRateMbps = fgRateMbps + bgRateMbps;
    double avgServiceDistM =
        (totalDemanding > 0) ? (sumDemandHorizDist / totalDemanding) : 0.0;
    double avgLosProbPct =
        (demandLosCount > 0) ? (100.0 * sumDemandLosProb / demandLosCount) : 0.0;
    const char *activeChannelModel =
        (gnbH > 30.0) ? "3GPP-TR36.777-UMa-AV" : "3GPP-TR38.901-UMa-Terrestrial";
    double serviceRatioPct = (totalDemanding > 0)
                                 ? (100.0 * static_cast<double>(totalServed) / totalDemanding)
                                 : 100.0;
    double avgSnrDb = (totalServed > 0) ? ((fgSumSnr + bgSumSnr) / totalServed) : 0.0;
    double fgAvgSnrDb = (fgServedCount > 0) ? (fgSumSnr / fgServedCount) : 0.0;
    double bgAvgSnrDb = (bgServedCount > 0) ? (bgSumSnr / bgServedCount) : 0.0;
    double avgCqi = (totalServed > 0) ? ((fgSumCqi + bgSumCqi) / totalServed) : 0.0;
    double avgRank = (enableMimo && fgRankCount > 0) ? (fgSumRank / fgRankCount) : 1.0;
    double avgDelayMs = (delayPktCount > 0) ? (sumDelayAll / delayPktCount) : 45.0;
    double pdrPct = (sumTxPkts > 0)
                        ? std::min(100.0, 100.0 * static_cast<double>(sumRxPkts) / sumTxPkts)
                        : 0.0;
    uint64_t lostPkts = (sumTxPkts >= sumRxPkts) ? (sumTxPkts - sumRxPkts) : 0;

    // 5G IAB Backhaul link status (3GPP TR 36.777 UMa-AV)
    double bhDx = uavX - kVehicleX;
    double bhDy = uavY - kVehicleY;
    double bhDz = std::max(1.0, uavH - kVehicleMastH);
    double bhHorizM = std::hypot(bhDx, bhDy);
    double bhDist3d = std::max(1.0, std::sqrt(bhDx * bhDx + bhDy * bhDy + bhDz * bhDz));
    double hEff = std::max(22.5, uavH);
    double d1 = std::max(460.0 * std::log10(hEff) - 700.0, 18.0);
    double p1 = std::max(100.0, 4300.0 * std::log10(hEff) - 3800.0);
    double bhLosProb = (bhHorizM <= d1)
                           ? 1.0
                           : (d1 / bhHorizM + std::exp(-bhHorizM / p1) * (1.0 - d1 / bhHorizM));
    double bhLogD = std::log10(bhDist3d);
    double bhLosMean = kAlphaLosDb + kBetaLos * bhLogD;
    double bhNlosMean = std::max(bhLosMean, kAlphaNlosDb + kBetaNlos * bhLogD + kUrbanClutterLossDb);
    double bhLossDb = bhLosProb * bhLosMean + (1.0 - bhLosProb) * bhNlosMean;
    double bhSnrDb = (kIabTxPowerDbm + kIabBeamGainDb - bhLossDb) - (kNoiseDbm + 3.01);
    double bhCapMbps = kIabBandwidthMhz * std::log2(1.0 + std::pow(10.0, std::max(-20.0, bhSnrDb) / 10.0));
    const char *bhStatus = directVehicle ? "DIRECT_TX" : ((bhSnrDb >= 5.0) ? "CONNECTED" : "DEGRADED");
    double bhOutSnr = directVehicle ? avgSnrDb : bhSnrDb;
    int bhCqi = 1, bhMcs = 0;
    const char *bhMod = "QPSK";
    Compute5gNrLinkMetrics(bhOutSnr, bhCqi, bhMcs, bhMod);

    double gzX = (uavX / kScaleXy) - 100.0;
    double gzY = (uavY / kScaleXy) - 100.0;
    double gzZ = uavH / 5.0;

    auto tTotal1 = std::chrono::steady_clock::now();
    double computeMs = std::chrono::duration<double, std::milli>(tTotal1 - tTotal0).count();
    double prbOccPct = 100.0 * static_cast<double>(rbgOccBg) / totalRbgs;

    std::ostringstream json;
    json << std::fixed << std::setprecision(3);
    json << "{\"engine\":\"" << (splitActive ? "5G-LENA-SplitUE-v5.3" : "5G-LENA-NR-v5.3")
         << "\",\"step\":" << stepCount
         << ",\"req_step_id\":" << reqStepId
         << ",\"sim_time_s\":" << Simulator::Now().GetSeconds()
         << ",\"window_ms\":" << windowMs
         << ",\"compute_ms\":" << computeMs
         << ",\"numerology\":" << numerology
         << ",\"active_users\":" << activeUsers
         << ",\"direct_vehicle\":" << (directVehicle ? "true" : "false")
         << ",\"uav\":{"
         << "\"x\":" << uavX << ",\"y\":" << uavY << ",\"h\":" << uavH
         << ",\"gz_x\":" << gzX << ",\"gz_y\":" << gzY << ",\"gz_z\":" << gzZ
         << "},\"summary\":{"
         << "\"total_users\":" << activeUsers
         << ",\"total_rate_mbps\":" << totalRateMbps
         << ",\"service_ratio_pct\":" << serviceRatioPct
         << ",\"demanding_count\":" << totalDemanding
         << ",\"served_count\":" << totalServed
         << ",\"urllc_served\":" << (fgUrllcServed + bgUrllcServed)
         << ",\"embb_served\":" << (fgEmbbServed + bgEmbbServed)
         << ",\"avg_service_dist_m\":" << avgServiceDistM
         << ",\"avg_snr_db\":" << avgSnrDb
         << ",\"avg_cqi\":" << avgCqi
         << ",\"avg_delay_ms\":" << avgDelayMs
         << ",\"pdr_pct\":" << pdrPct
         << ",\"tx_packets\":" << sumTxPkts
         << ",\"rx_packets\":" << sumRxPkts
         << ",\"lost_packets\":" << lostPkts
         << "},\"split_ue\":{"
         << "\"mode\":\"" << (splitActive ? "MULTI_FIDELITY_SPLIT_UE" : "MONOLITHIC_FULL_STACK") << "\""
         << ",\"fg_pool\":" << fgUsers
         << ",\"fg_demanding\":" << fgDemandingCount
         << ",\"fg_served\":" << fgServedCount
         << ",\"fg_rate_mbps\":" << fgRateMbps
         << ",\"bg_users\":" << bgUsersCount
         << ",\"bg_demanding\":" << bgDemandingCount
         << ",\"bg_served\":" << bgServedCount
         << ",\"bg_rate_mbps\":" << bgRateMbps
         << ",\"rbg_total\":" << totalRbgs
         << ",\"rbg_occupied_bg\":" << rbgOccBg
         << ",\"rbg_free_fg\":" << (totalRbgs - rbgOccBg)
         << ",\"prb_occupancy_pct\":" << prbOccPct
         << ",\"bg_iot_db\":" << deltaNfDb
         << ",\"fg_sticky_count\":" << fgStickyCount
         << ",\"fg_reassign_count\":" << fgReassignCount
         << ",\"fg_measured_snr_count\":" << fgMeasuredSnrCount
         << ",\"fg_avg_snr_db\":" << fgAvgSnrDb
         << ",\"bg_avg_snr_db\":" << bgAvgSnrDb
         << ",\"fg_avg_delay_ms\":" << avgDelayMs
         << ",\"fg_bw_mhz\":" << fgFreeBwMhz
         << ",\"bg_bw_mhz\":" << bgAllocBwMhz
         << ",\"channel_model\":\"" << activeChannelModel << "\""
         << ",\"avg_los_prob_pct\":" << std::setprecision(1) << avgLosProbPct
         << ",\"coverage_radius_m\":" << covRadius5dBM
         << ",\"high_rate_radius_m\":" << covRadius15dBM << std::setprecision(3)
         << ",\"metrics_note\":\"FG=native_5GLENA_PHY_MAC_RLC_UDP; BG=analytical_UMa_coupled_via_RBG_mask_and_IoT\""
         << ",\"bg_model_us\":" << bgModelUs
         << ",\"sim_run_ms\":" << simRunMs
         << "},\"mimo\":{"
         << "\"enabled\":" << (enableMimo ? "true" : "false")
         << ",\"gnb_array\":\"" << gnbArrayLabel << "\""
         << ",\"ue_array\":\"" << ueArrayLabel << "\""
         << ",\"gnb_elements\":" << gnbElems
         << ",\"ue_elements\":" << ueElems
         << ",\"gnb_ports\":" << gnbPorts
         << ",\"ue_ports\":" << uePorts
         << ",\"max_rank\":" << static_cast<int>(maxRank)
         << ",\"avg_rank\":" << std::setprecision(2) << avgRank << std::setprecision(3)
         << ",\"beamforming\":\"" << (enableMimo ? beamformingMethod : "None") << "\""
         << ",\"codebook\":\"" << (enableMimo ? (gnbPorts > 2 ? "TypeOneSp" : "TwoPort") : "SISO") << "\""
         << ",\"pm_search\":\"" << (enableMimo ? pmSearchMethod : "None") << "\""
         << ",\"array_gain_db\":" << std::setprecision(2) << bfArrayGainDb << std::setprecision(3)
         << "},\"backhaul\":{"
         << "\"vehicle_x\":" << kVehicleX << ",\"vehicle_y\":" << kVehicleY
         << ",\"dist_m\":" << (directVehicle ? 0.0 : bhDist3d)
         << ",\"horiz_m\":" << (directVehicle ? 0.0 : bhHorizM)
         << ",\"los_prob\":" << (directVehicle ? 1.0 : bhLosProb)
         << ",\"snr_db\":" << bhOutSnr
         << ",\"cqi\":" << bhCqi << ",\"mcs\":" << bhMcs
         << ",\"modulation\":\"" << bhMod << "\""
         << ",\"capacity_mbps\":" << (directVehicle ? totalRateMbps : bhCapMbps)
         << ",\"status\":\"" << bhStatus << "\""
         << "},\"users\":[";

    for (uint32_t i = 0; i < activeUsers; ++i) {
      if (i > 0) json << ",";
      char uid[16];
      std::snprintf(uid, sizeof(uid), "user_%02u", i + 1);
      const auto &lu = lUsers[i];
      const auto &uo = userOut[i];
      double bwRatio = uo.bwMhz / bwMhz;
      json << "{\"idx\":" << i
           << ",\"id\":\"" << uid << "\""
           << ",\"x\":" << std::setprecision(1) << lu.x
           << ",\"y\":" << lu.y
           << ",\"horiz_dist_m\":" << lu.horizDist
           << ",\"snr_db\":" << std::setprecision(2) << uo.snrDb
           << ",\"cqi\":" << uo.cqi
           << ",\"rank\":" << uo.rank
           << ",\"modulation\":\"" << uo.modulation << "\""
           << ",\"slice\":\"" << (lu.isUrllc ? "URLLC" : "eMBB") << "\""
           << ",\"fidelity\":\"" << uo.fidelity << "\""
           << ",\"fg_slot\":" << uo.fgSlot
           << ",\"metric_source\":\"" << uo.metricSource << "\""
           << ",\"demand\":" << lu.demand
           << ",\"served\":" << uo.served
           << ",\"bw_mhz\":" << std::setprecision(2) << uo.bwMhz
           << ",\"bw_ratio\":" << std::setprecision(3) << bwRatio
           << ",\"rate_mbps\":" << std::setprecision(2) << uo.rateMbps
           << ",\"delay_ms\":" << std::setprecision(2) << uo.delayMs
           << "}" << std::setprecision(3);
    }
    json << "]}";

    std::string resp = json.str();
    sendto(sockfd, resp.data(), resp.size(), 0,
           reinterpret_cast<const sockaddr *>(&cliAddr), cliLen);

    if (stepCount <= 3 || stepCount % 25 == 0) {
      std::cout << "[5G-LENA step=" << stepCount
                << (splitActive ? " SplitUE" : " Mono")
                << "] J=" << activeUsers << " (FG=" << fgUsers << ",BG=" << bgUsersCount
                << ") RBG_occ=" << rbgOccBg << "/" << totalRbgs
                << " IoT=+" << std::setprecision(1) << deltaNfDb << "dB"
                << " R_s=" << serviceRatioPct << "% (" << totalServed << "/" << totalDemanding
                << ") Rate=" << std::setprecision(2) << totalRateMbps
                << "Mbps RI=" << avgRank
                << " Delay=" << avgDelayMs << "ms PDR=" << std::setprecision(1)
                << pdrPct << "% (" << computeMs << "ms)" << std::endl;
    }
  }

  close(sockfd);
  Simulator::Destroy();
  return 0;
}
