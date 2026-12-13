#include "ns3/core-module.h"
#include "ns3/network-module.h"
#include "ns3/mobility-module.h"
#include "ns3/propagation-module.h"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

using namespace ns3;

namespace {

constexpr int MAX_USERS = 80;
constexpr int DEFAULT_USERS = 30;

// 5G NR Sub-6 GHz (3GPP TR 38.901 UMa n78, 3.5 GHz, 20 MHz) A2G Parameters
constexpr double kTxPowerWatts = 4.0;                       // Pt = 4.0 W (36.02 dBm, 5G NR UAV-gNB)
constexpr double kTxPowerDbm = 36.020599913279625;          // 10 * log10(4.0 / 1e-3) dBm
constexpr double kAntennaGainDb = 5.0;                      // UAV-gNB 5G NR sector/patch antenna gain (dBi)
constexpr double kEirpDbm = kTxPowerDbm + kAntennaGainDb;   // 41.0206 dBm EIRP
constexpr double kTotalBandwidthHz = 20.0e6;                // B = 20 MHz (5G NR n78)
constexpr double kTotalBandwidthMhz = 20.0;
constexpr double kNoiseDbm = -101.0;                        // Thermal noise + NF over 20 MHz
constexpr double kSnrThresholdDb = 5.0;                     // 3GPP TS 38.214 5G NR QPSK/CQI>=4 threshold (dB)
constexpr double kEnvEta = 12.08;                           // Dense Urban + Foliage LoS param eta
constexpr double kEnvVarSigma = 0.11;                       // Dense Urban + Foliage LoS param varsigma
constexpr double kAlphaLosDb = 38.88;                       // 3GPP TR 38.901 UMa LoS @ 3.5 GHz: 28 + 20*log10(3.5)
constexpr double kAlphaNlosDb = 24.42;                      // 3GPP TR 38.901 UMa NLoS @ 3.5 GHz: 13.54 + 20*log10(3.5)
constexpr double kBetaLos = 22.0;                           // 3GPP TR 38.901 UMa LoS distance slope
constexpr double kBetaNlos = 39.08;                         // 3GPP TR 38.901 UMa NLoS urban distance slope
constexpr double kUrbanClutterLossDb = 4.0;                 // Urban foliage & building clutter loss on NLoS (dB)
constexpr double kShadowLosVar = 16.0;                      // sigma_LoS = 4.0 dB (3GPP UMa LoS)
constexpr double kShadowNlosVar = 36.0;                     // sigma_NLoS = 6.0 dB (3GPP UMa NLoS)
constexpr double kSnrMaxRefDb = 27.0;                       // Reference SNR_max for normalized rate r_dtr

// Tactical Military Vehicle 5G IAB Backhaul Parameters (Gazebo (-76, -76) <-> (240, 240))
constexpr double kVehicleX = 240.0;
constexpr double kVehicleY = 240.0;
constexpr double kVehicleMastH = 25.0;                      // Elevated telescopic mast (m)
constexpr double kIabBeamGainDb = 12.0;                     // Directional MIMO beamforming gain (dBi)
constexpr double kIabBandwidthMhz = 40.0;                   // Dedicated 5G IAB backhaul carrier (MHz)

/**
 * Custom NS-3 PropagationLossModel implementing the probabilistic LoS/NLoS
 * 5G NR Air-to-Ground emergency communication channel (3GPP n78, 3.5 GHz).
 */
class AlHouraniEmergencyLossModel : public PropagationLossModel {
public:
  static TypeId GetTypeId() {
    static TypeId tid =
        TypeId("ns3::AlHouraniEmergencyLossModel")
            .SetParent<PropagationLossModel>()
            .SetGroupName("Propagation")
            .AddConstructor<AlHouraniEmergencyLossModel>();
    return tid;
  }

  AlHouraniEmergencyLossModel() {
    m_shadowLosRng = CreateObject<NormalRandomVariable>();
    m_shadowLosRng->SetAttribute("Mean", DoubleValue(0.0));
    m_shadowLosRng->SetAttribute("Variance", DoubleValue(kShadowLosVar));
    m_shadowNlosRng = CreateObject<NormalRandomVariable>();
    m_shadowNlosRng->SetAttribute("Mean", DoubleValue(0.0));
    m_shadowNlosRng->SetAttribute("Variance", DoubleValue(kShadowNlosVar));
  }

  ~AlHouraniEmergencyLossModel() override = default;

  void SetShadowEnabled(bool enabled) { m_shadowEnabled = enabled; }

  double CalcLosProb(Ptr<MobilityModel> uav, Ptr<MobilityModel> user) const {
    Vector pu = uav->GetPosition();
    Vector pj = user->GetPosition();
    double dx = pu.x - pj.x;
    double dy = pu.y - pj.y;
    double h = std::max(1.0, std::abs(pu.z - pj.z));
    double d3d = std::max(h, std::sqrt(dx * dx + dy * dy + h * h));
    double phiDeg = std::asin(std::clamp(h / d3d, 0.0, 1.0)) * (180.0 / M_PI);
    return 1.0 / (1.0 + kEnvEta * std::exp(-kEnvVarSigma * (phiDeg - kEnvEta)));
  }

private:
  double DoCalcRxPower(double txPowerDbm, Ptr<MobilityModel> a,
                       Ptr<MobilityModel> b) const override {
    Vector pa = a->GetPosition();
    Vector pb = b->GetPosition();
    double dx = pa.x - pb.x;
    double dy = pa.y - pb.y;
    double h = std::max(1.0, std::abs(pa.z - pb.z));
    double d3d = std::max(1.0, std::sqrt(dx * dx + dy * dy + h * h));

    double phiDeg = std::asin(std::clamp(h / d3d, 0.0, 1.0)) * (180.0 / M_PI);
    double pLos =
        1.0 / (1.0 + kEnvEta * std::exp(-kEnvVarSigma * (phiDeg - kEnvEta)));
    double pNlos = 1.0 - pLos;

    double logD = std::log10(d3d);
    double lLosMean = kAlphaLosDb + kBetaLos * logD;
    double lNlosMean = std::max(lLosMean, kAlphaNlosDb + kBetaNlos * logD + kUrbanClutterLossDb);
    double gLos = m_shadowEnabled ? m_shadowLosRng->GetValue() : 0.0;
    double gNlos = m_shadowEnabled ? m_shadowNlosRng->GetValue() : 0.0;
    double lAvg = pLos * (lLosMean + gLos) + pNlos * (lNlosMean + gNlos);

    return txPowerDbm - lAvg;
  }

  int64_t DoAssignStreams(int64_t stream) override {
    m_shadowLosRng->SetStream(stream);
    m_shadowNlosRng->SetStream(stream + 1);
    return 2;
  }

  Ptr<NormalRandomVariable> m_shadowLosRng;
  Ptr<NormalRandomVariable> m_shadowNlosRng;
  bool m_shadowEnabled = true;
};

NS_OBJECT_ENSURE_REGISTERED(AlHouraniEmergencyLossModel);

/**
 * Map downlink SNR (dB) to 3GPP TS 38.214 5G NR CQI (1-15), MCS (0-27), and Modulation.
 */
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

std::vector<double> ExtractArray(const std::string &json,
                                 const std::string &key) {
  std::vector<double> out;
  std::string pat = "\"" + key + "\"";
  size_t pos = json.find(pat);
  if (pos == std::string::npos) {
    return out;
  }
  pos = json.find('[', pos + pat.size());
  if (pos == std::string::npos) {
    return out;
  }
  size_t end = json.find(']', pos + 1);
  if (end == std::string::npos) {
    return out;
  }
  std::string body = json.substr(pos + 1, end - pos - 1);
  for (char &c : body) {
    if (c == ',' || c == '\n' || c == '\r' || c == '\t') {
      c = ' ';
    }
  }
  std::istringstream iss(body);
  double val = 0.0;
  while (iss >> val) {
    out.push_back(val);
  }
  return out;
}

bool ExtractBool(const std::string &json, const std::string &key,
                 bool defVal = false) {
  std::string pat = "\"" + key + "\"";
  size_t pos = json.find(pat);
  if (pos == std::string::npos) {
    return defVal;
  }
  pos = json.find(':', pos + pat.size());
  if (pos == std::string::npos) {
    return defVal;
  }
  size_t subEnd = std::min(json.size(), pos + 16);
  std::string sub = json.substr(pos + 1, subEnd - (pos + 1));
  if (sub.find("true") != std::string::npos || sub.find("1") != std::string::npos) {
    return true;
  }
  if (sub.find("false") != std::string::npos || sub.find("0") != std::string::npos) {
    return false;
  }
  return defVal;
}

} // namespace

int main(int argc, char *argv[]) {
  uint16_t port = 9999;
  CommandLine cmd(__FILE__);
  cmd.AddValue("port", "UDP server port for ROS2-NS3 Emergency Co-Sim", port);
  cmd.Parse(argc, argv);

  NodeContainer uavNode;
  uavNode.Create(1);

  NodeContainer vehicleNode;
  vehicleNode.Create(1);

  NodeContainer userNodes;
  userNodes.Create(MAX_USERS);

  MobilityHelper mobility;
  mobility.SetMobilityModel("ns3::ConstantPositionMobilityModel");
  mobility.Install(uavNode);
  mobility.Install(vehicleNode);
  mobility.Install(userNodes);

  Ptr<MobilityModel> uavMob = uavNode.Get(0)->GetObject<MobilityModel>();
  uavMob->SetPosition(Vector(350.0, 350.0, 75.0));

  Ptr<MobilityModel> vehicleMob = vehicleNode.Get(0)->GetObject<MobilityModel>();
  vehicleMob->SetPosition(Vector(kVehicleX, kVehicleY, kVehicleMastH));

  for (int i = 0; i < MAX_USERS; ++i) {
    double ux = 200.0 + (1600.0 * (i % 6)) / 5.0;
    double uy = 200.0 + (1600.0 * ((i / 6) % 5)) / 4.0;
    userNodes.Get(i)->GetObject<MobilityModel>()->SetPosition(
        Vector(ux, uy, 0.0));
  }

  Ptr<AlHouraniEmergencyLossModel> a2gLoss =
      CreateObject<AlHouraniEmergencyLossModel>();

  int sockfd = socket(AF_INET, SOCK_DGRAM, 0);
  if (sockfd < 0) {
    std::cerr << "[NS-3] Failed to create UDP socket\n";
    return 1;
  }

  int reuse = 1;
  setsockopt(sockfd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));

  sockaddr_in servaddr{};
  servaddr.sin_family = AF_INET;
  servaddr.sin_addr.s_addr = INADDR_ANY;
  servaddr.sin_port = htons(port);

  if (bind(sockfd, reinterpret_cast<const sockaddr *>(&servaddr),
           sizeof(servaddr)) < 0) {
    std::cerr << "[NS-3] Failed to bind UDP port " << port << "\n";
    close(sockfd);
    return 1;
  }

  std::cout << "[NS-3] UAV-Assisted 5G NR Emergency Network Server listening on UDP port "
            << port << " (1 Aerial BS UAV, up to " << MAX_USERS
            << " Maxwell-Boltzmann Mobile Users, 3.5 GHz n78, B=20 MHz, Pt=4.0 W)\n"
            << std::flush;

  uint64_t stepCount = 0;
  int activeUsers = DEFAULT_USERS;
  std::vector<int> demands(MAX_USERS, 1);
  std::vector<int> reqAssoc(MAX_USERS, 1);
  std::vector<double> reqBw(MAX_USERS, 1.0 / DEFAULT_USERS);

  const double maxRefRateMbps =
      kTotalBandwidthMhz *
      std::log2(1.0 + std::pow(10.0, kSnrMaxRefDb / 10.0));

  char buffer[32768];

  while (true) {
    sockaddr_in cliaddr{};
    socklen_t len = sizeof(cliaddr);
    ssize_t n = recvfrom(sockfd, buffer, sizeof(buffer) - 1, 0,
                         reinterpret_cast<sockaddr *>(&cliaddr), &len);
    if (n <= 0) {
      continue;
    }
    buffer[n] = '\0';
    std::string req(buffer, static_cast<size_t>(n));

    bool directVehicle = false;
    if (!req.empty() && req[0] == '{') {
      bool det = ExtractBool(req, "deterministic", false);
      directVehicle = ExtractBool(req, "direct_vehicle", false);
      a2gLoss->SetShadowEnabled(!det);

      std::vector<double> uavArr = ExtractArray(req, "uav");
      if (uavArr.size() >= 3) {
        double ux = std::clamp(uavArr[0], 0.0, 2000.0);
        double uy = std::clamp(uavArr[1], 0.0, 2000.0);
        double uh = std::clamp(uavArr[2], 5.0, 200.0);
        uavMob->SetPosition(Vector(ux, uy, uh));
      }

      std::vector<double> usrArr = ExtractArray(req, "users");
      if (usrArr.size() >= 2) {
        activeUsers =
            std::clamp(static_cast<int>(usrArr.size() / 2), 1, MAX_USERS);
        for (int i = 0; i < activeUsers; ++i) {
          double xj = std::clamp(usrArr[2 * i], 0.0, 2000.0);
          double yj = std::clamp(usrArr[2 * i + 1], 0.0, 2000.0);
          userNodes.Get(i)->GetObject<MobilityModel>()->SetPosition(
              Vector(xj, yj, 0.0));
        }
      }

      std::vector<double> demArr = ExtractArray(req, "demands");
      if (!demArr.empty()) {
        for (int i = 0; i < activeUsers; ++i) {
          demands[i] =
              (i < static_cast<int>(demArr.size()) && demArr[i] > 0.5) ? 1 : 0;
        }
      }

      std::vector<double> assocArr = ExtractArray(req, "assoc");
      if (!assocArr.empty()) {
        for (int i = 0; i < activeUsers; ++i) {
          reqAssoc[i] =
              (i < static_cast<int>(assocArr.size()) && assocArr[i] > 0.5) ? 1
                                                                           : 0;
        }
      } else {
        std::fill(reqAssoc.begin(), reqAssoc.begin() + activeUsers, 1);
      }

      std::vector<double> bwArr = ExtractArray(req, "bw");
      if (!bwArr.empty()) {
        for (int i = 0; i < activeUsers; ++i) {
          reqBw[i] = (i < static_cast<int>(bwArr.size()))
                         ? std::max(0.0, bwArr[i])
                         : 0.0;
        }
      } else {
        std::fill(reqBw.begin(), reqBw.begin() + activeUsers, 1.0);
      }
    } else {
      // Legacy fallback: "POS gx gy gz" in Gazebo [-100, 100] coordinates
      std::istringstream iss(req);
      std::string tag;
      iss >> tag;
      if (tag == "POS") {
        double gx = -65.0, gy = -65.0, gz = 15.0;
        if (iss >> gx >> gy >> gz) {
          double wx = std::clamp((gx + 100.0) * 10.0, 0.0, 2000.0);
          double wy = std::clamp((gy + 100.0) * 10.0, 0.0, 2000.0);
          double wh = std::clamp(gz * 5.0, 5.0, 200.0);
          uavMob->SetPosition(Vector(wx, wy, wh));
        }
      }
    }

    stepCount++;
    Vector uPos = uavMob->GetPosition();
    Ptr<MobilityModel> txMob = directVehicle ? vehicleMob : uavMob;
    Vector txPos = txMob->GetPosition();

    struct UserEval {
      double x = 0.0;
      double y = 0.0;
      double horizDist = 0.0;
      double dist3d = 0.0;
      double rssiDbm = -130.0;
      double snrDb = -25.0;
      double specEff = 0.0;
      double losProb = 0.0;
      int demand = 0;
      int covered = 0;
      int served = 0;
      double bwRatio = 0.0;
      double bwMhz = 0.0;
      double rateMbps = 0.0;
      double delayMs = 50.0;
      int cqi = 1;
      int mcs = 0;
      const char *modulation = "QPSK";
      const char *slice = "eMBB";
    };

    std::vector<UserEval> evals(activeUsers);
    int demandingCount = 0;
    int coveredDemandCount = 0;
    int servedCount = 0;
    double sumDemandHorizDist = 0.0;

    // Pass 1: Physical channel & coverage evaluation in NS-3 (UAV-gNB or Direct Vehicle)
    for (int i = 0; i < activeUsers; ++i) {
      Ptr<MobilityModel> jMob = userNodes.Get(i)->GetObject<MobilityModel>();
      Vector jPos = jMob->GetPosition();
      double dx = txPos.x - jPos.x;
      double dy = txPos.y - jPos.y;
      double hDist = std::hypot(dx, dy);
      double d3d = txMob->GetDistanceFrom(jMob);

      double rxDbm = a2gLoss->CalcRxPower(kEirpDbm, txMob, jMob);
      double snrDb = rxDbm - kNoiseDbm;
      double snrLin = std::pow(10.0, std::max(-20.0, snrDb) / 10.0);
      double spec = std::log2(1.0 + snrLin);
      double pLos = a2gLoss->CalcLosProb(txMob, jMob);

      evals[i].x = jPos.x;
      evals[i].y = jPos.y;
      evals[i].horizDist = hDist;
      evals[i].dist3d = d3d;
      evals[i].rssiDbm = rxDbm;
      evals[i].snrDb = snrDb;
      evals[i].specEff = spec;
      evals[i].losProb = pLos;
      evals[i].demand = demands[i];
      evals[i].covered = (snrDb >= kSnrThresholdDb) ? 1 : 0;
      evals[i].slice = (i % 5 == 0) ? "URLLC" : "eMBB";
      Compute5gNrLinkMetrics(snrDb, evals[i].cqi, evals[i].mcs, evals[i].modulation);

      if (evals[i].demand == 1) {
        demandingCount++;
        sumDemandHorizDist += hDist;
        if (evals[i].covered == 1) {
          coveredDemandCount++;
          if (reqAssoc[i] == 1) {
            evals[i].served = 1;
            servedCount++;
          }
        }
      }
    }

    // Ensure if covered demanding users exist and DRL sent all-zero assoc, best covered user connects
    if (servedCount == 0 && coveredDemandCount > 0) {
      int bestIdx = -1;
      double bestSnr = -1e9;
      for (int i = 0; i < activeUsers; ++i) {
        if (evals[i].demand == 1 && evals[i].covered == 1 &&
            evals[i].snrDb > bestSnr) {
          bestSnr = evals[i].snrDb;
          bestIdx = i;
        }
      }
      if (bestIdx >= 0) {
        evals[bestIdx].served = 1;
        servedCount = 1;
      }
    }

    // Pass 2: Enforce 5G NR OFDMA bandwidth budget with URLLC slice priority boost
    double bwWeightSum = 0.0;
    for (int i = 0; i < activeUsers; ++i) {
      if (evals[i].served == 1) {
        double sliceBoost = (std::strcmp(evals[i].slice, "URLLC") == 0) ? 1.35 : 1.0;
        bwWeightSum += std::max(1e-6, reqBw[i]) * sliceBoost;
      }
    }

    double totalRateMbps = 0.0;
    double sumSnrServed = 0.0;
    double sumDelayServed = 0.0;
    double sumCqiServed = 0.0;
    int urllcServed = 0;
    int embbServed = 0;

    for (int i = 0; i < activeUsers; ++i) {
      if (evals[i].served == 1 && bwWeightSum > 0.0) {
        bool isUrllc = (std::strcmp(evals[i].slice, "URLLC") == 0);
        double sliceBoost = isUrllc ? 1.35 : 1.0;
        evals[i].bwRatio = (std::max(1e-6, reqBw[i]) * sliceBoost) / bwWeightSum;
        evals[i].bwMhz = evals[i].bwRatio * kTotalBandwidthMhz;
        // R_j(t) = B_j(t) * log2(1 + Gamma_j(t))
        evals[i].rateMbps = evals[i].bwMhz * evals[i].specEff;
        // 5G NR slot + propagation + transmission delay (URLLC mini-slot vs eMBB)
        double propMs = (evals[i].dist3d / 3.0e8) * 1000.0;
        double txMs = (1024.0 * 8.0) /
                      std::max(1e4, evals[i].rateMbps * 1.0e6) * 1000.0;
        double procMs = isUrllc ? 0.5 : 1.2;
        evals[i].delayMs = procMs + propMs + txMs;

        totalRateMbps += evals[i].rateMbps;
        sumSnrServed += evals[i].snrDb;
        sumDelayServed += evals[i].delayMs;
        sumCqiServed += static_cast<double>(evals[i].cqi);
        if (isUrllc) {
          urllcServed++;
        } else {
          embbServed++;
        }
      } else {
        evals[i].bwRatio = 0.0;
        evals[i].bwMhz = 0.0;
        evals[i].rateMbps = 0.0;
        evals[i].delayMs = 45.0;
      }
    }

    double serviceRatio =
        (demandingCount > 0)
            ? (static_cast<double>(servedCount) / demandingCount)
            : 1.0;
    double avgServiceDistM =
        (demandingCount > 0) ? (sumDemandHorizDist / demandingCount) : 0.0;
    double normDtr = std::clamp(totalRateMbps / maxRefRateMbps, 0.0, 1.5);
    double avgSnrDb = (servedCount > 0) ? (sumSnrServed / servedCount) : 0.0;
    double avgDelayMs =
        (servedCount > 0) ? (sumDelayServed / servedCount) : 45.0;
    double avgCqi = (servedCount > 0) ? (sumCqiServed / servedCount) : 0.0;

    double gzX = (uPos.x / 10.0) - 100.0;
    double gzY = (uPos.y / 10.0) - 100.0;
    double gzZ = uPos.z / 5.0;

    // 5G IAB Backhaul Link evaluation (UAV-gNB <-> Tactical Military Vehicle, 3GPP TR 36.777 UMa-AV)
    double bhDx = uPos.x - kVehicleX;
    double bhDy = uPos.y - kVehicleY;
    double bhDz = std::max(1.0, uPos.z - kVehicleMastH);
    double bhHorizM = std::hypot(bhDx, bhDy);
    double bhDist3d = std::max(1.0, std::sqrt(bhDx * bhDx + bhDy * bhDy + bhDz * bhDz));
    double hEff = std::max(22.5, uPos.z);
    double d1 = std::max(460.0 * std::log10(hEff) - 700.0, 18.0);
    double p1 = std::max(100.0, 4300.0 * std::log10(hEff) - 3800.0);
    double bhLosProb = (bhHorizM <= d1)
                           ? 1.0
                           : (d1 / bhHorizM + std::exp(-bhHorizM / p1) * (1.0 - d1 / bhHorizM));
    double bhLogD = std::log10(bhDist3d);
    double bhLosMean = kAlphaLosDb + kBetaLos * bhLogD;
    double bhNlosMean = std::max(bhLosMean, kAlphaNlosDb + kBetaNlos * bhLogD + kUrbanClutterLossDb);
    double bhLossDb = bhLosProb * bhLosMean + (1.0 - bhLosProb) * bhNlosMean;
    double bhNoiseDbm = kNoiseDbm + 3.01; // 40 MHz vs 20 MHz (+3 dB)
    double bhSnrDb = (kTxPowerDbm + kIabBeamGainDb - bhLossDb) - bhNoiseDbm;
    double bhSnrLin = std::pow(10.0, std::max(-20.0, bhSnrDb) / 10.0);
    double bhCapMbps = kIabBandwidthMhz * std::log2(1.0 + bhSnrLin);
    int bhCqi = 1, bhMcs = 0;
    const char *bhMod = "QPSK";
    const char *bhStatus = (bhSnrDb >= 5.0) ? "CONNECTED" : "DEGRADED";
    if (directVehicle) {
      bhStatus = "DIRECT_TX";
      bhCapMbps = totalRateMbps;
      bhSnrDb = avgSnrDb;
      bhDist3d = 0.0;
      bhHorizM = 0.0;
      bhLosProb = 1.0;
      bhCqi = static_cast<int>(std::round(avgCqi));
    }
    Compute5gNrLinkMetrics(bhSnrDb, bhCqi, bhMcs, bhMod);

    std::ostringstream json;
    json << std::fixed << std::setprecision(3);
    json << "{\"step\":" << stepCount << ",\"uav\":{"
         << "\"x\":" << uPos.x << ",\"y\":" << uPos.y << ",\"h\":" << uPos.z
         << ",\"gz_x\":" << gzX << ",\"gz_y\":" << gzY << ",\"gz_z\":" << gzZ
         << "},\"backhaul\":{"
         << "\"vehicle_x\":" << kVehicleX << ",\"vehicle_y\":" << kVehicleY
         << ",\"dist_m\":" << bhDist3d << ",\"horiz_m\":" << bhHorizM
         << ",\"los_prob\":" << bhLosProb << ",\"snr_db\":" << bhSnrDb
         << ",\"cqi\":" << bhCqi << ",\"mcs\":" << bhMcs
         << ",\"modulation\":\"" << bhMod << "\""
         << ",\"capacity_mbps\":" << bhCapMbps
         << ",\"status\":\"" << bhStatus << "\""
         << "},\"users\":[";

    for (int i = 0; i < activeUsers; ++i) {
      if (i > 0) {
        json << ",";
      }
      json << "{\"id\":\"user_" << std::setw(2) << std::setfill('0') << (i + 1)
           << std::setfill(' ') << "\""
           << ",\"idx\":" << i << ",\"x\":" << evals[i].x
           << ",\"y\":" << evals[i].y << ",\"demand\":" << evals[i].demand
           << ",\"covered\":" << evals[i].covered
           << ",\"served\":" << evals[i].served
           << ",\"horiz_dist_m\":" << evals[i].horizDist
           << ",\"dist_3d_m\":" << evals[i].dist3d
           << ",\"rssi_dbm\":" << evals[i].rssiDbm
           << ",\"snr_db\":" << evals[i].snrDb
           << ",\"spec_eff\":" << evals[i].specEff
           << ",\"los_prob\":" << evals[i].losProb
           << ",\"bw_ratio\":" << evals[i].bwRatio
           << ",\"bw_mhz\":" << evals[i].bwMhz
           << ",\"rate_mbps\":" << evals[i].rateMbps
           << ",\"delay_ms\":" << evals[i].delayMs
           << ",\"cqi\":" << evals[i].cqi
           << ",\"mcs\":" << evals[i].mcs
           << ",\"modulation\":\"" << evals[i].modulation << "\""
           << ",\"slice\":\"" << evals[i].slice << "\"}";
    }

    json << "],\"summary\":{"
         << "\"total_rate_mbps\":" << totalRateMbps
         << ",\"total_tput_kbps\":" << (totalRateMbps * 1000.0)
         << ",\"norm_dtr\":" << normDtr
         << ",\"service_ratio\":" << serviceRatio
         << ",\"service_ratio_pct\":" << (serviceRatio * 100.0)
         << ",\"avg_pdr_pct\":" << (serviceRatio * 100.0)
         << ",\"avg_service_dist_m\":" << avgServiceDistM
         << ",\"demanding_count\":" << demandingCount
         << ",\"covered_count\":" << coveredDemandCount
         << ",\"served_count\":" << servedCount
         << ",\"total_users\":" << activeUsers
         << ",\"avg_snr_db\":" << avgSnrDb
         << ",\"avg_delay_ms\":" << avgDelayMs
         << ",\"avg_cqi\":" << avgCqi
         << ",\"urllc_served\":" << urllcServed
         << ",\"embb_served\":" << embbServed << "}}\n";

    std::string reply = json.str();
    sendto(sockfd, reply.c_str(), reply.size(), 0,
           reinterpret_cast<const sockaddr *>(&cliaddr), len);

    if (stepCount % 7 == 1) {
      std::ostringstream termLog;
      termLog << std::fixed << std::setprecision(2);
      termLog << "\n================ [NS-3 5G NR n78 STEP #" << stepCount
              << "] ================\n"
              << "  * UAV-gNB (5G NR) : Wireless=(" << uPos.x << ", " << uPos.y
              << ", H=" << uPos.z << "m) | Gazebo=(" << gzX << ", " << gzY
              << ", " << gzZ << "m)\n"
              << "  * Network Slicing : Serving " << servedCount << " / "
              << demandingCount << " (URLLC=" << urllcServed << ", eMBB=" << embbServed
              << ", J=" << activeUsers << ") -> Service Ratio = " << (serviceRatio * 100.0) << "%\n"
              << "  * 5G NR 20 MHz    : Sum Rate = " << totalRateMbps
              << " Mbps (Avg CQI=" << avgCqi
              << ") | Avg Dist = " << avgServiceDistM
              << " m | Avg SNR = " << avgSnrDb
              << " dB | Avg Delay = " << avgDelayMs << " ms\n"
              << "  * 5G IAB Backhaul : UAV <-> Military Vehicle (240,240) Dist=" << bhDist3d
              << " m | LoS=" << (bhLosProb * 100.0) << "% | SNR=" << bhSnrDb
              << " dB (CQI " << bhCqi << " " << bhMod << ") | Cap=" << bhCapMbps
              << " Mbps [" << bhStatus << "]\n";
      std::cout << termLog.str() << std::flush;

      const char *projEnv = std::getenv("WIC_PROJECT_DIR");
      std::string logPath = std::string(projEnv ? projEnv : "/home/doantuyen/WIC-2026") + "/ns3_live.log";
      std::ofstream logFile(logPath, std::ios::out | std::ios::app);
      if (logFile.is_open()) {
        logFile << termLog.str();
      }
    }
  }

  close(sockfd);
  return 0;
}
