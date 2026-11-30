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

// Baseline Paper Parameters (Chu et al., Drones 2026, 10, 233 - Table 2 & Section 2.2)
constexpr double kTxPowerWatts = 0.5;                       // Pt = 0.5 W
constexpr double kTxPowerDbm = 26.989700043360187;          // 10 * log10(0.5 / 1e-3) dBm
constexpr double kTotalBandwidthHz = 10.0e6;                // B = 10 MHz
constexpr double kTotalBandwidthMhz = 10.0;
constexpr double kNoiseDbm = -105.0;                        // sigma^2 = -105 dBm
constexpr double kSnrThresholdDb = 15.0;                    // delta = 15 dB
constexpr double kEnvEta = 9.61;                            // Al-Hourani urban LoS param eta
constexpr double kEnvVarSigma = 0.16;                       // Al-Hourani urban LoS param varsigma
constexpr double kAlphaLosDb = 39.44;                       // 2.0 GHz FSPL @ 1m (38.44) + 1.0 dB LoS
constexpr double kAlphaNlosDb = 58.44;                      // 2.0 GHz FSPL @ 1m (38.44) + 20.0 dB NLoS
constexpr double kBetaLos = 20.0;
constexpr double kBetaNlos = 20.0;
constexpr double kSnrMaxRefDb = 28.0;                       // Reference SNR_max for normalized rate r_dtr

/**
 * Custom NS-3 PropagationLossModel implementing the probabilistic LoS/NLoS
 * Air-to-Ground emergency communication channel of Chu et al. (Drones 2026, 10, 233, Eqs. 5-9).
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
    m_shadowRng = CreateObject<NormalRandomVariable>();
    m_shadowRng->SetAttribute("Mean", DoubleValue(0.0));
    m_shadowRng->SetAttribute("Variance", DoubleValue(1.0)); // sigma_G = 1.0 dB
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
    double gShadow = m_shadowEnabled ? m_shadowRng->GetValue() : 0.0;
    double lLos = kAlphaLosDb + kBetaLos * logD + gShadow;
    double lNlos = kAlphaNlosDb + kBetaNlos * logD + gShadow;
    double lAvg = pLos * lLos + pNlos * lNlos;

    return txPowerDbm - lAvg;
  }

  int64_t DoAssignStreams(int64_t stream) override {
    m_shadowRng->SetStream(stream);
    return 1;
  }

  Ptr<NormalRandomVariable> m_shadowRng;
  bool m_shadowEnabled = true;
};

NS_OBJECT_ENSURE_REGISTERED(AlHouraniEmergencyLossModel);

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

  NodeContainer userNodes;
  userNodes.Create(MAX_USERS);

  MobilityHelper mobility;
  mobility.SetMobilityModel("ns3::ConstantPositionMobilityModel");
  mobility.Install(uavNode);
  mobility.Install(userNodes);

  Ptr<MobilityModel> uavMob = uavNode.Get(0)->GetObject<MobilityModel>();
  uavMob->SetPosition(Vector(350.0, 350.0, 75.0));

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

  std::cout << "[NS-3] UAV-Assisted Emergency OFDMA Network Server listening on UDP port "
            << port << " (1 Aerial BS UAV, up to " << MAX_USERS
            << " Maxwell-Boltzmann Mobile Users, B=10 MHz, Pt=0.5 W)\n"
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

    if (!req.empty() && req[0] == '{') {
      bool det = ExtractBool(req, "deterministic", false);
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
    };

    std::vector<UserEval> evals(activeUsers);
    int demandingCount = 0;
    int coveredDemandCount = 0;
    int servedCount = 0;
    double sumDemandHorizDist = 0.0;

    // Pass 1: Physical channel & coverage evaluation in NS-3
    for (int i = 0; i < activeUsers; ++i) {
      Ptr<MobilityModel> jMob = userNodes.Get(i)->GetObject<MobilityModel>();
      Vector jPos = jMob->GetPosition();
      double dx = uPos.x - jPos.x;
      double dy = uPos.y - jPos.y;
      double hDist = std::hypot(dx, dy);
      double d3d = uavMob->GetDistanceFrom(jMob);

      double rxDbm = a2gLoss->CalcRxPower(kTxPowerDbm, uavMob, jMob);
      double snrDb = rxDbm - kNoiseDbm;
      double snrLin = std::pow(10.0, std::max(-20.0, snrDb) / 10.0);
      double spec = std::log2(1.0 + snrLin);
      double pLos = a2gLoss->CalcLosProb(uavMob, jMob);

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

    // Pass 2: Enforce OFDMA total bandwidth constraint C6: sum_{j in M(t)} b_j(t) = 1
    double bwWeightSum = 0.0;
    for (int i = 0; i < activeUsers; ++i) {
      if (evals[i].served == 1) {
        bwWeightSum += std::max(1e-6, reqBw[i]);
      }
    }

    double totalRateMbps = 0.0;
    double sumSnrServed = 0.0;
    double sumDelayServed = 0.0;

    for (int i = 0; i < activeUsers; ++i) {
      if (evals[i].served == 1 && bwWeightSum > 0.0) {
        evals[i].bwRatio = std::max(1e-6, reqBw[i]) / bwWeightSum;
        evals[i].bwMhz = evals[i].bwRatio * kTotalBandwidthMhz;
        // Eq. (15): R_j(t) = B_j(t) * log2(1 + Gamma_j(t))
        evals[i].rateMbps = evals[i].bwMhz * evals[i].specEff;
        // Packet transmission + propagation delay for 1024-byte emergency frame
        double propMs = (evals[i].dist3d / 3.0e8) * 1000.0;
        double txMs = (1024.0 * 8.0) /
                      std::max(1e4, evals[i].rateMbps * 1.0e6) * 1000.0;
        evals[i].delayMs = 1.2 + propMs + txMs;

        totalRateMbps += evals[i].rateMbps;
        sumSnrServed += evals[i].snrDb;
        sumDelayServed += evals[i].delayMs;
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

    double gzX = (uPos.x / 10.0) - 100.0;
    double gzY = (uPos.y / 10.0) - 100.0;
    double gzZ = uPos.z / 5.0;

    std::ostringstream json;
    json << std::fixed << std::setprecision(3);
    json << "{\"step\":" << stepCount << ",\"uav\":{"
         << "\"x\":" << uPos.x << ",\"y\":" << uPos.y << ",\"h\":" << uPos.z
         << ",\"gz_x\":" << gzX << ",\"gz_y\":" << gzY << ",\"gz_z\":" << gzZ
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
           << ",\"delay_ms\":" << evals[i].delayMs << "}";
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
         << ",\"avg_delay_ms\":" << avgDelayMs << "}}\n";

    std::string reply = json.str();
    sendto(sockfd, reply.c_str(), reply.size(), 0,
           reinterpret_cast<const sockaddr *>(&cliaddr), len);

    if (stepCount % 7 == 1) {
      std::ostringstream termLog;
      termLog << std::fixed << std::setprecision(2);
      termLog << "\n================ [NS-3 EMERGENCY OFDMA STEP #" << stepCount
              << "] ================\n"
              << "  * UAV Aerial BS : Wireless=(" << uPos.x << ", " << uPos.y
              << ", H=" << uPos.z << "m) | Gazebo=(" << gzX << ", " << gzY
              << ", " << gzZ << "m)\n"
              << "  * Service Status: Serving " << servedCount << " / "
              << demandingCount << " demanding users (Covered="
              << coveredDemandCount << ", Total J=" << activeUsers
              << ") -> Service Ratio = " << (serviceRatio * 100.0) << "%\n"
              << "  * OFDMA 10 MHz  : Sum Rate = " << totalRateMbps
              << " Mbps (r_dtr=" << normDtr
              << ") | Avg Dist = " << avgServiceDistM
              << " m | Avg SNR = " << avgSnrDb
              << " dB | Avg Delay = " << avgDelayMs << " ms\n";
      std::cout << termLog.str() << std::flush;

      const char *envProjDir = std::getenv("PBL3_PROJECT_DIR");
#ifdef PBL3_PROJECT_DIR
      std::string projDir = (envProjDir && envProjDir[0] != '\0') ? envProjDir : PBL3_PROJECT_DIR;
#else
      std::string projDir = (envProjDir && envProjDir[0] != '\0') ? envProjDir : ".";
#endif
      std::ofstream logFile(projDir + "/ns3_live.log",
                            std::ios::out | std::ios::app);
      if (logFile.is_open()) {
        logFile << termLog.str();
      }
    }
  }

  close(sockfd);
  return 0;
}
