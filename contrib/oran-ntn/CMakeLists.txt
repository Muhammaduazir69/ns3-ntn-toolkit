set(source_files
    # Core O-RAN framework
    model/oran-ntn-e2-interface.cc
    model/oran-ntn-e2-path.cc
    model/oran-ntn-gated-error-model.cc
    model/oran-ntn-a1-interface.cc
    model/oran-ntn-conflict-manager.cc
    model/oran-ntn-xapp-base.cc
    model/oran-ntn-near-rt-ric.cc
    model/oran-ntn-space-ric.cc
    model/oran-ntn-sat-bridge.cc
    # R2.7 — measured per-stage breakdown of the FULL control loop
    model/oran-ntn-loop-latency-probe.cc
    # WS-C — digital-twin prediction consumer (closes the twin<->sim loop)
    model/oran-ntn-twin-prediction-consumer.cc
    # T8 — canonical WG3 KPM metric-ID alignment (Roadmap §3 T8)
    model/oran-ntn-kpm-canonical-ids.cc
    # 4.1.3 — E2SM-RC v1.03 Style 3 Connected-Mode Mobility (Roadmap §4.1.3)
    model/oran-ntn-rc-style3.cc
    # 4.1.4 — NIST-pattern SQLite data repository (Roadmap §4.1.4)
    model/oran-ntn-data-repository.cc
    # 4.1.11 — OSC-aligned A1 policy schema registry (Roadmap §4.1.11)
    model/oran-ntn-a1-policy-schema.cc
    # T4 — Service-Model plugin ABI + first two concrete SMs (Roadmap §3 T4)
    model/oran-ntn-service-model.cc
    model/oran-ntn-service-model-kpm.cc
    model/oran-ntn-service-model-rc.cc
    # 4.1.6 — E2SM-CCC v1.00 SM plugin (Roadmap §4.1.6)
    model/oran-ntn-service-model-ccc.cc
    # 4.1.7 — NTN-Ephemeris (SIB19) SM plugin (Roadmap §4.1.7)
    model/oran-ntn-service-model-ntn-ephemeris.cc
    # 4.1.9 — CU/DU/RU split with per-entity E2 termination (Roadmap §4.1.9)
    model/oran-ntn-split-gnb.cc
    model/oran-ntn-f1-interface.cc
    model/oran-ntn-ofh-interface.cc
    helper/oran-ntn-split-gnb-helper.cc
    # 4.1.12 — Two-stage NN precoder + codebook beamformer (Roadmap §4.1.12)
    model/oran-ntn-mmimo-codebook.cc
    model/oran-ntn-mmimo-precoder-xapp.cc
    # T2 — ASN.1-PER codec for E2AP / E2SM-KPM / E2SM-RC (Roadmap §3 T2)
    asn1/asn1-per-codec.cc
    # T3 — SCTP / TCP E2 listener for FlexRIC bridge (Roadmap §3 T3)
    flexric-bridge/e2-transport.cc
    flexric-bridge/e2-listener.cc
    # Original xApps
    model/oran-ntn-xapp-ho-predict.cc
    model/oran-ntn-xapp-beam-hop.cc
    model/oran-ntn-xapp-slice-manager.cc
    model/oran-ntn-xapp-doppler-comp.cc
    model/oran-ntn-xapp-tn-ntn-steering.cc
    # Phase 2: mmWave NTN physical layer
    model/oran-ntn-mmwave-beamforming.cc
    model/oran-ntn-channel-model.cc
    model/oran-ntn-ntn-scheduler.cc
    model/oran-ntn-link-adaptation-tables.cc
    model/oran-ntn-phy-kpm-extractor.cc
    model/oran-ntn-dual-connectivity.cc
    # Phase 3: AI/ML integration via ns3-ai
    model/oran-ntn-gym-handover.cc
    model/oran-ntn-gym-beam-hop.cc
    model/oran-ntn-gym-slice.cc
    model/oran-ntn-gym-steering.cc
    model/oran-ntn-gym-predictive.cc
    model/oran-ntn-federated-learning.cc
    # Phase 4: Advanced xApps
    model/oran-ntn-xapp-interference-mgmt.cc
    model/oran-ntn-xapp-energy-harvest.cc
    model/oran-ntn-xapp-predictive-alloc.cc
    model/oran-ntn-xapp-multi-conn.cc
    # Phase 5: Enhanced Space RIC
    model/oran-ntn-space-ric-inference.cc
    model/oran-ntn-isl-header.cc
    # Phase 5: THz-NTN xApps
    model/oran-ntn-xapp-thz-beam-mgmt.cc
    model/oran-ntn-xapp-thz-spectrum.cc
    model/oran-ntn-xapp-thz-ris.cc
    model/oran-ntn-xapp-isac.cc
    # WS3 — multi-tier RIC + cross-domain SMO + ONNX inference (AI-Native plan)
    model/oran-ntn-rt-ric.cc
    model/oran-ntn-ric-placement.cc
    model/oran-ntn-contact-plan.cc
    model/oran-ntn-authority-lease.cc
    model/oran-ntn-cross-domain.cc
    model/oran-ntn-onnx-xapp.cc
    # WS4 — payload options / FH split / platform spec / role switch
    model/oran-ntn-fh-split.cc
    model/ntn-platform-spec.cc
    # Wave 2 M2: E2 as packets over the feeder (opt-in)
    model/oran-ntn-e2-transport.cc
    # Helper
    helper/oran-ntn-helper.cc
    # Wave 2 M2: actuator registry + measured KPM producer on NtnRealStackHelper
    helper/oran-ntn-real-stack-binding.cc
)

set(header_files
    # Core O-RAN framework
    model/oran-ntn-types.h
    model/oran-ntn-e2-interface.h
    model/oran-ntn-e2-path.h
    model/oran-ntn-gated-error-model.h
    model/oran-ntn-a1-interface.h
    model/oran-ntn-conflict-manager.h
    model/oran-ntn-xapp-base.h
    model/oran-ntn-near-rt-ric.h
    model/oran-ntn-space-ric.h
    model/oran-ntn-sat-bridge.h
    # R2.7 — measured per-stage breakdown of the FULL control loop
    model/oran-ntn-loop-latency-probe.h
    model/oran-ntn-twin-prediction-consumer.h
    model/oran-ntn-kpm-canonical-ids.h
    # 4.1.1 — FlexRIC field-name parity (Roadmap §4.1.1)
    model/oran-ntn-flexric-types.h
    # 4.1.3 — E2SM-RC v1.03 Style 3 Connected-Mode Mobility (Roadmap §4.1.3)
    model/oran-ntn-rc-style3.h
    # 4.1.4 — NIST-pattern SQLite data repository (Roadmap §4.1.4)
    model/oran-ntn-data-repository.h
    # 4.1.11 — OSC-aligned A1 policy schema registry (Roadmap §4.1.11)
    model/oran-ntn-a1-policy-schema.h
    # T4 — Service-Model plugin ABI + first two concrete SMs (Roadmap §3 T4)
    model/oran-ntn-service-model.h
    model/oran-ntn-service-model-kpm.h
    model/oran-ntn-service-model-rc.h
    # 4.1.6 — E2SM-CCC v1.00 SM plugin (Roadmap §4.1.6)
    model/oran-ntn-service-model-ccc.h
    # 4.1.7 — NTN-Ephemeris (SIB19) SM plugin (Roadmap §4.1.7)
    model/oran-ntn-service-model-ntn-ephemeris.h
    # 4.1.9 — CU/DU/RU split with per-entity E2 termination (Roadmap §4.1.9)
    model/oran-ntn-split-gnb.h
    model/oran-ntn-f1-interface.h
    model/oran-ntn-ofh-interface.h
    helper/oran-ntn-split-gnb-helper.h
    # 4.1.12 — Two-stage NN precoder + codebook beamformer (Roadmap §4.1.12)
    model/oran-ntn-mmimo-codebook.h
    model/oran-ntn-mmimo-precoder-xapp.h
    # T2 — ASN.1-PER codec for E2AP / E2SM-KPM / E2SM-RC (Roadmap §3 T2)
    asn1/asn1-per-codec.h
    # T3 — SCTP / TCP E2 listener for FlexRIC bridge (Roadmap §3 T3)
    flexric-bridge/e2-message-types.h
    flexric-bridge/e2-transport.h
    flexric-bridge/e2-listener.h
    # Original xApps
    model/oran-ntn-xapp-ho-predict.h
    model/oran-ntn-xapp-beam-hop.h
    model/oran-ntn-xapp-slice-manager.h
    model/oran-ntn-xapp-doppler-comp.h
    model/oran-ntn-xapp-tn-ntn-steering.h
    # Phase 2: mmWave NTN physical layer
    model/oran-ntn-mmwave-beamforming.h
    model/oran-ntn-channel-model.h
    model/oran-ntn-ntn-scheduler.h
    model/oran-ntn-link-adaptation-tables.h
    model/oran-ntn-phy-kpm-extractor.h
    model/oran-ntn-dual-connectivity.h
    # Phase 3: AI/ML integration
    model/oran-ntn-gym-handover.h
    model/oran-ntn-gym-beam-hop.h
    model/oran-ntn-gym-slice.h
    model/oran-ntn-gym-steering.h
    model/oran-ntn-gym-predictive.h
    model/oran-ntn-msg-interface.h
    model/oran-ntn-federated-learning.h
    # Phase 4: Advanced xApps
    model/oran-ntn-xapp-interference-mgmt.h
    model/oran-ntn-xapp-energy-harvest.h
    model/oran-ntn-xapp-predictive-alloc.h
    model/oran-ntn-xapp-multi-conn.h
    # Phase 5: Enhanced Space RIC
    model/oran-ntn-space-ric-inference.h
    model/oran-ntn-isl-header.h
    # Phase 5: THz-NTN xApps
    model/oran-ntn-xapp-thz-beam-mgmt.h
    model/oran-ntn-xapp-thz-spectrum.h
    model/oran-ntn-xapp-thz-ris.h
    model/oran-ntn-xapp-isac.h
    # WS3 — multi-tier RIC + cross-domain SMO + ONNX inference (AI-Native plan)
    model/oran-ntn-rt-ric.h
    model/oran-ntn-ric-placement.h
    model/oran-ntn-contact-plan.h
    model/oran-ntn-authority-lease.h
    model/oran-ntn-cross-domain.h
    model/oran-ntn-onnx-xapp.h
    # WS4 — payload options / FH split / platform spec / role switch
    model/oran-ntn-fh-split.h
    model/ntn-platform-spec.h
    model/oran-ntn-e2-transport.h
    # Helper
    helper/oran-ntn-helper.h
    helper/oran-ntn-real-stack-binding.h
)

set(test_sources
    test/oran-ntn-test-suite.cc
    test/oran-ntn-multi-tier-ric-test.cc
    test/oran-ntn-feeder-mgmt-test.cc
    test/oran-ntn-ws4-test.cc
    test/oran-ntn-indepth-test.cc
)

set(oran_ntn_extra_libs "")
if(${ENABLE_SQLITE})
    list(APPEND oran_ntn_extra_libs ${SQLite3_LIBRARIES})
endif()
# T3: libsctp for SCTP E2 transport (linked when the library is found; runtime
# fallback to TCP when it or the kernel SCTP module is unavailable).
find_library(SCTP_LIB sctp)
if(SCTP_LIB)
    list(APPEND oran_ntn_extra_libs ${SCTP_LIB})
endif()
# WS3 — optional ONNX Runtime for OranNtnOnnxXapp (MIT; graceful fallback to
# the registered heuristic when absent). Mirrors ns3-ai-ntn's libtensorflow
# auto-detect pattern.
find_path(ONNXRUNTIME_INCLUDE_DIR onnxruntime_cxx_api.h
          PATH_SUFFIXES onnxruntime onnxruntime/core/session)
find_library(ONNXRUNTIME_LIB onnxruntime)
if(ONNXRUNTIME_INCLUDE_DIR AND ONNXRUNTIME_LIB)
    message(STATUS "ONNX Runtime found; OranNtnOnnxXapp real inference enabled")
    add_definitions(-DHAVE_ONNXRUNTIME)
    include_directories(${ONNXRUNTIME_INCLUDE_DIR})
    list(APPEND oran_ntn_extra_libs ${ONNXRUNTIME_LIB})
else()
    message(STATUS "ONNX Runtime not found; OranNtnOnnxXapp uses heuristic fallback")
endif()

build_lib(
    LIBNAME oran-ntn
    SOURCE_FILES ${source_files}
    HEADER_FILES ${header_files}
    LIBRARIES_TO_LINK
        ${libcore}
        ${libnetwork}
        ${libmobility}
        ${libspectrum}
        ${libpropagation}
        ${libinternet}
        ${libpoint-to-point}
        ${libapplications}
        ${libsatellite}
        ${libmmwave}
        ${libns3-ai-ntn}
        ${libntn-traffic}
        ${libntn-slice}
        ${libnr}
        ${libthz-ntn}
        ${oran_ntn_extra_libs}
    TEST_SOURCES ${test_sources}
)

# The in-depth suite (oran-ntn-indepth) measures a UDP flow with FlowMonitor
# and feeds it into the E2 node. Only the test library links flow-monitor.
if(TARGET oran-ntn-test)
  target_link_libraries(oran-ntn-test ${libflow-monitor})
endif()
