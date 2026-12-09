const GRID_SIZE = 30;
const GRID_STEP = 0.0008;
const SIM_TICK_MS = 500;          // Simulation tick interval (ms)
const DRONE_SPEED_CLEAR = 65;     // km/h in clear weather
const DRONE_SPEED_WIND = 45;      // km/h in wind
const DRONE_SPEED_STORM = 25;     // km/h in storm

// Cold-Chain & Security Constants
const COLD_TEMP_MIN = 2.0;
const COLD_TEMP_MAX = 6.0;
const COLD_TEMP_NOMINAL = 3.8;
const DELIVERY_GEOFENCE_RADIUS_M = 180;
const RELAY_HANDOFF_MS = 1600;

const MEDICAL_CARGOS = [
    { name: "Emergency AED (Cardiac Arrest)", type: "BYSTANDER DEFIBRILLATOR", icon: "⚡", priority: "CRITICAL", weight: "1.4kg", urgency: 1.0, isAed: true },
    { name: "Emergency Heart", type: "HUMAN ORGAN", icon: "🫀", priority: "CRITICAL", weight: "1.2kg", urgency: 1.0 },
    { name: "Insulin Batch #42", type: "REFRIGERATED MEDICINE", icon: "🌡️", priority: "HIGH", weight: "3.5kg", urgency: 1.0 },
    { name: "First Aid Kit - XL", type: "TRAUMA SUPPLIES", icon: "🩹", priority: "NORMAL", weight: "5.0kg", urgency: 0.0 },
    { name: "O+ Blood Units", type: "FLUID THERAPY", icon: "🩸", priority: "CRITICAL", weight: "2.4kg", urgency: 1.0 },
    { name: "Antivenom Vial", type: "EMERGENCY SERUM", icon: "🧪", priority: "HIGH", weight: "0.8kg", urgency: 1.0 },
    { name: "Surgical Tools", type: "STERILE EQUIPMENT", icon: "✂️", priority: "NORMAL", weight: "4.2kg", urgency: 0.0 }
];

function speak(text) {
    if ('speechSynthesis' in window) {
        window.speechSynthesis.cancel();
        const u = new SpeechSynthesisUtterance(text);
        u.volume = 0.6;
        u.rate = 1.05;
        u.pitch = 0.95;
        window.speechSynthesis.speak(u);
    }
}

let state = {
    dronePos: { x: 0, y: 0 },
    droneLatLng: [31.1048, 77.1734],
    centerLatLng: [31.1048, 77.1734],
    targetLatLng: null,          // Active flight leg target
    finalTargetLatLng: null,     // Final delivery destination (differs from targetLatLng during Relay Leg 1)
    predictedPath: [],
    hospitals: [],
    obstacles: [],
    geofences: [],
    geofenceWarning: false,
    battery: 500.0,
    playing: false,
    controlMode: 'AI',
    interval: null,
    weather: 'CLEAR',
    flightPath: [],
    currentCargo: MEDICAL_CARGOS[0],
    initialBattery: 500.0,
    totalDistance: 0,
    missionHistory: [],
    missionEvents: [],
    currentSerial: "SR-ALPHA",
    currentSectorLabel: "Shimla, Himachal Pradesh, India",
    hospitalFilterType: "ALL",

    // Feature 1: Cold-Chain Monitor & Auto-Reroute
    payloadTemp: COLD_TEMP_NOMINAL,
    tempSpikeActive: false,
    coldDiverted: false,
    divertHub: null,

    // Feature 2: Multi-Drone Relay-Hop Range Extension
    relayMode: false,
    relayStage: 'DIRECT',        // 'DIRECT' | 'LEG_1' | 'HANDOFF' | 'LEG_2' | 'COMPLETE'
    relayHub: null,
    leg1Dist: 0,
    leg2Dist: 0,
    handoffInProgress: false,
    handoffTimeout: null,

    // Feature 3: Geofence + 4-Digit Receiver OTP Lock
    deliveryOtp: '4829',
    otpRevealed: false,
    insideDeliveryGeofence: false,
    awaitingOtpRelease: false,
    otpVerified: false,

    // Feature 4: Delivery Mode & Live Impact Metrics
    deliveryMode: 'PAD',         // 'PAD' | 'WINCH' | 'TETHER'
    lastTimeSavedStr: '--:--',
    lastRoadEtaStr: '--:--',
    lastDroneEtaStr: '--:--',

    // Global Cap 1: AED Bystander Dispatch (Sweden Everdrone)
    aedMode: false,
    patientSosPin: null,

    // Global Cap 2: Metro Air-Bridge Network (Switzerland Matternet)
    airBridgeActive: false,
    airBridgeNodes: [],
    airBridgeShuttles: [],
    airBridgeDeliveries: 0,
    airBridgeInterval: null,

    // Global Cap 4: Automated UTM Airspace Deconfliction (U-Space / FAA UTM)
    utmAltitude: 120,
    utmCorridor: 'CORRIDOR-A',
    utmConflictActive: false,
    utmConflictCenter: null,
    utmAirAmbPos: null,
    utmAirAmbVector: null,
    utmWaypoint: null
};

// Map Layer Objects
let map, droneMarker, trailPolyline, predictedPolyline;
let relayLeg1Polyline, relayLeg2Polyline, reroutePolyline, utmCorridorPolyline;
let relayHubMarker, deliveryGeofenceCircle, patientSosMarker, tetherPrecisionCircle;
let utmConflictCircle, utmAirAmbMarker;
let airBridgeLines = [];
let airBridgeNodeMarkers = [];
let airBridgeShuttleMarkers = [];
let hospitalMarkers = [];
let obstacleMarkers = [];
let geofencePolygons = [];
let ghostMarkers = [];

// DOM Elements
const actionLog = document.getElementById('action-log');
const batteryVal = document.getElementById('battery-val');
const batteryBar = document.getElementById('battery-bar');
const batteryBox = document.getElementById('battery-box');

const btnStart = document.getElementById('btn-start');
const btnReset = document.getElementById('btn-reset');
const btnEmergency = document.getElementById('btn-emergency');
const statusBadge = document.getElementById('status-badge');
const signalBadge = document.getElementById('signal-badge');
const noLandingBadge = document.getElementById('no-landing-badge');
const signalLostOverlay = document.getElementById('signal-lost-overlay');
const criticalAlert = document.getElementById('critical-alert');

const modeAiBtn = document.getElementById('mode-ai');
const modeManualBtn = document.getElementById('mode-manual');
const dpadControls = document.getElementById('dpad-controls');

const weatherBadge = document.getElementById('weather-badge');
const hazardBadge = document.getElementById('hazard-badge');
const speedBadge = document.getElementById('speed-badge');
const reticle = document.getElementById('reticle');

const inputLat = document.getElementById('target-lat');
const inputLng = document.getElementById('target-lng');
const citySearchInput = document.getElementById('city-search');
const btnSearch = document.getElementById('btn-search');
const hospitalFilterInput = document.getElementById('hospital-filter-input');
const hospitalTypeTabs = document.getElementById('hospital-type-tabs');
const hospitalDirectoryList = document.getElementById('hospital-directory-list');
const hospitalCountBadge = document.getElementById('hospital-count-badge');

const cargoName = document.getElementById('cargo-name');
const cargoType = document.getElementById('cargo-type');
const cargoIcon = document.getElementById('cargo-icon');
const cargoPriority = document.getElementById('cargo-priority');
const cargoWeight = document.getElementById('cargo-weight');

const reviewModal = document.getElementById('mission-review-modal');
const btnReviewCloseActual = document.getElementById('btn-review-close');
const reviewGrade = document.getElementById('review-grade');
const reviewStatus = document.getElementById('review-status');
const reviewDest = document.getElementById('review-dest');
const reviewDist = document.getElementById('review-dist');
const reviewTime = document.getElementById('review-time');
const reviewTrgtDist = document.getElementById('review-trgt-dist');
const reviewBatteryBar = document.getElementById('review-battery-bar');
const reviewModeTag = document.getElementById('review-mode-tag');
const reviewColdTag = document.getElementById('review-cold-tag');
const reviewSavedTag = document.getElementById('review-saved-tag');
const historyList = document.getElementById('history-list');
const btnExportLogs = document.getElementById('btn-export-logs');

const weatherOverlay = document.getElementById('weather-effect-overlay');
const fpvCamera = document.getElementById('fpv-camera');
const fpvLabel = document.getElementById('fpv-label');
const fpvCoord = document.getElementById('fpv-coord');

const cargoModal = document.getElementById('cargo-modal');
const cargoSelectionGrid = document.getElementById('cargo-selection-grid');
const btnConfirmCargo = document.getElementById('btn-confirm-cargo');
const btnCancelCargo = document.getElementById('btn-cancel-cargo');

const fleetAlpha = document.getElementById('fleet-alpha');
const fleetBeta = document.getElementById('fleet-beta');
const fleetGamma = document.getElementById('fleet-gamma');
const fleetAlphaStatus = document.getElementById('fleet-alpha-status');
const fleetBetaStatus = document.getElementById('fleet-beta-status');

// Feature 1 DOM: Cold-Chain
const coldchainBadge = document.getElementById('coldchain-badge');
const coldchainTempVal = document.getElementById('coldchain-temp-val');
const coldchainBox = document.getElementById('coldchain-box');
const coldchainBarFill = document.getElementById('coldchain-bar-fill');
const coldchainDiversionNote = document.getElementById('coldchain-diversion-note');
const btnTempSpike = document.getElementById('btn-temp-spike');
const btnTempStabilize = document.getElementById('btn-temp-stabilize');
const coldchainAlertBanner = document.getElementById('coldchain-alert-banner');
const coldchainAlertTitle = document.getElementById('coldchain-alert-title');
const coldchainAlertDesc = document.getElementById('coldchain-alert-desc');

// Feature 2 DOM: Relay-Hop
const toggleRelayHop = document.getElementById('toggle-relay-hop');
const relayModeBadge = document.getElementById('relay-mode-badge');
const relayHandoffStatus = document.getElementById('relay-handoff-status');
const relayHubNameEl = document.getElementById('relay-hub-name');
const relayDistanceVal = document.getElementById('relay-distance-val');
const relayHandoffBanner = document.getElementById('relay-handoff-banner');
const relayBannerDesc = document.getElementById('relay-banner-desc');

// Feature 3 DOM: Geofence + OTP
const geofenceLockBadge = document.getElementById('geofence-lock-badge');
const geofenceStatusBox = document.getElementById('geofence-status-box');
const geofenceIcon = document.getElementById('geofence-icon');
const geofenceStatusText = document.getElementById('geofence-status-text');
const geofenceDistanceText = document.getElementById('geofence-distance-text');
const otpCodeDisplay = document.getElementById('otp-code-display');
const btnToggleOtpView = document.getElementById('btn-toggle-otp-view');
const btnGenOtp = document.getElementById('btn-gen-otp');
const otpInput = document.getElementById('otp-input');
const btnVerifyOtp = document.getElementById('btn-verify-otp');
const otpFeedback = document.getElementById('otp-feedback');
const btnAutofillOtp = document.getElementById('btn-autofill-otp');

const otpArrivalModal = document.getElementById('otp-arrival-modal');
const otpModalModeDesc = document.getElementById('otp-modal-mode-desc');
const otpModalCodeHint = document.getElementById('otp-modal-code-hint');
const otpModalInput = document.getElementById('otp-modal-input');
const btnModalVerifyOtp = document.getElementById('btn-modal-verify-otp');
const otpModalFeedback = document.getElementById('otp-modal-feedback');
const btnModalAutofill = document.getElementById('btn-modal-autofill');

// Feature 4 DOM: Delivery Mode & Impact Bar
const deliveryModePadBtn = document.getElementById('delivery-mode-pad');
const deliveryModeWinchBtn = document.getElementById('delivery-mode-winch');
const deliveryModeTetherBtn = document.getElementById('delivery-mode-tether');
const tetherTelemetryBox = document.getElementById('tether-telemetry-box');
const tetherPrecisionVal = document.getElementById('tether-precision-val');
const tetherLineVal = document.getElementById('tether-line-val');
const impactRoadEta = document.getElementById('impact-road-eta');
const impactDroneEta = document.getElementById('impact-drone-eta');
const impactTimeSaved = document.getElementById('impact-time-saved');
const impactDeliveryPill = document.getElementById('impact-delivery-pill');
const impactColdPill = document.getElementById('impact-cold-pill');
const impactGeofencePill = document.getElementById('impact-geofence-pill');

// Global Capabilities DOM: AED, Air-Bridge, UTM
const btnAedSosPin = document.getElementById('btn-aed-sos-pin');
const aedModeBadge = document.getElementById('aed-mode-badge');
const aedComparisonCard = document.getElementById('aed-comparison-card');
const aedSurvivalTag = document.getElementById('aed-survival-tag');
const aedRoadEtaEl = document.getElementById('aed-road-eta');
const aedDroneEtaEl = document.getElementById('aed-drone-eta');
const aedTimeSavedEl = document.getElementById('aed-time-saved');
const aedBystanderStatus = document.getElementById('aed-bystander-status');
const smartLocationInput = document.getElementById('smart-location-input');
const btnSmartResolve = document.getElementById('btn-smart-resolve');
const btnAddrCardio = document.getElementById('btn-addr-cardio');
const btnAddrLanding = document.getElementById('btn-addr-landing');
const smartIntentFeedback = document.getElementById('smart-intent-feedback');

const toggleAirBridge = document.getElementById('toggle-airbridge');
const airbridgeStatusPanel = document.getElementById('airbridge-status-panel');
const airbridgeNodesCount = document.getElementById('airbridge-nodes-count');
const airbridgeShuttleStatus = document.getElementById('airbridge-shuttle-status');
const airbridgeLoopsCount = document.getElementById('airbridge-loops-count');

const utmAltitudeBadge = document.getElementById('utm-altitude-badge');
const btnUtmConflict = document.getElementById('btn-utm-conflict');
const btnUtmClear = document.getElementById('btn-utm-clear');
const utmAlertBanner = document.getElementById('utm-alert-banner');
const utmAlertTitle = document.getElementById('utm-alert-title');
const utmAlertDesc = document.getElementById('utm-alert-desc');

// Google Maps Preview Modal DOM
const gmapsPreviewModal = document.getElementById('gmaps-preview-modal');
const gmapsModalTitle = document.getElementById('gmaps-modal-title');
const gmapsModalSubtitle = document.getElementById('gmaps-modal-subtitle');
const gmapsApiKeyInput = document.getElementById('gmaps-api-key-input');
const btnGmapsSaveKey = document.getElementById('btn-gmaps-save-key');
const btnGmapsFree = document.getElementById('btn-gmaps-free');
const gmapsEmbedFrame = document.getElementById('gmaps-embed-frame');
const btnGmapsClose = document.getElementById('btn-gmaps-close');
const btnGmapsPlace = document.getElementById('btn-gmaps-place');
const btnGmapsDir = document.getElementById('btn-gmaps-dir');
const gmapsExternalLink = document.getElementById('gmaps-external-link');
const btnGmapsSmart = document.getElementById('btn-gmaps-smart');
const btnGmapsTarget = document.getElementById('btn-gmaps-target');

// Asset Icons
const droneIcon = L.icon({
    iconUrl: 'assets/drone.png', iconSize: [42, 42], iconAnchor: [21, 21], className: 'drone-icon-class'
});
const ghostDroneIcon = L.icon({
    iconUrl: 'assets/drone.png', iconSize: [28, 28], iconAnchor: [14, 14], className: 'drone-icon-class'
});
const hospitalIcon = L.icon({
    iconUrl: 'assets/hospital.png', iconSize: [54, 54], iconAnchor: [27, 27], className: 'hospital-icon-glow'
});
const smallHospitalIcon = L.icon({
    iconUrl: 'assets/hospital.png', iconSize: [36, 36], iconAnchor: [18, 18], className: 'hospital-icon-glow'
});
const houseIcon = L.icon({
    iconUrl: 'assets/house.png', iconSize: [30, 30], iconAnchor: [15, 15]
});
const mountainIcon = L.icon({
    iconUrl: 'assets/mountain.png', iconSize: [38, 38], iconAnchor: [19, 19]
});

// Geometry Helpers
function distanceKm(a, b) {
    if (!a || !b) return 0;
    const dlat = b[0] - a[0];
    const dlng = b[1] - a[1];
    return Math.sqrt(dlat * dlat + dlng * dlng) * 111;
}

function formatDuration(totalSeconds) {
    const s = Math.max(0, Math.round(totalSeconds));
    const mins = Math.floor(s / 60);
    const secs = s % 60;
    return `${mins.toString().padStart(2, '0')}:${secs.toString().padStart(2, '0')}`;
}

function logMissionEvent(category, detail) {
    const now = new Date();
    const ts = now.toTimeString().slice(0, 8);
    state.missionEvents.push(`[${ts}] ${category}: ${detail}`);
}

function escapeHtml(str) {
    return String(str || '')
        .replace(/&/g, '&amp;')
        .replace(/</g, '&lt;')
        .replace(/>/g, '&gt;')
        .replace(/"/g, '&quot;')
        .replace(/'/g, '&#39;');
}

function formatHospitalAddress(tags = {}, lat, lng, sectorLabel) {
    if (tags["addr:full"]) {
        return { address: tags["addr:full"], needsReverseAddress: false };
    }

    const streetParts = [tags["addr:housename"], tags["addr:housenumber"], tags["addr:street"]].filter(Boolean);
    const areaParts = [
        tags["addr:place"] || tags["addr:suburb"] || tags["addr:neighbourhood"] || tags["addr:locality"],
        tags["addr:city"] || tags["addr:town"] || tags["addr:village"],
        tags["addr:state_district"] || tags["addr:district"],
        tags["addr:state"],
        tags["addr:postcode"]
    ].filter(Boolean);

    const uniqueParts = [];
    const seen = new Set();
    [streetParts.join(' '), ...areaParts].forEach(p => {
        const clean = p.trim();
        if (clean && !seen.has(clean.toLowerCase())) {
            seen.add(clean.toLowerCase());
            uniqueParts.push(clean);
        }
    });

    if (uniqueParts.length >= 2) {
        return { address: uniqueParts.join(', '), needsReverseAddress: streetParts.length === 0 };
    }

    const fallbackSector = sectorLabel || "India";
    if (uniqueParts.length === 1) {
        return { address: `${uniqueParts[0]}, ${fallbackSector}`, needsReverseAddress: true };
    }

    return {
        address: `Near ${fallbackSector} (${lat.toFixed(4)}, ${lng.toFixed(4)})`,
        needsReverseAddress: true
    };
}

function extractFacilityDetails(tags = {}, name = '', sizeCategory = 'MAJOR') {
    const lower = (name || '').toLowerCase();
    const rawSpec = (tags['healthcare:speciality'] || '').replace(/;/g, ', ').replace(/_/g, ' ').trim();
    let specialty = '';
    if (rawSpec) {
        specialty = rawSpec.split(',').slice(0, 2).map(s => s.trim().replace(/\b\w/g, c => c.toUpperCase())).join(', ');
    } else if (lower.includes('eye') || lower.includes('netra') || lower.includes('ophthalm')) {
        specialty = 'Ophthalmology / Eye';
    } else if (lower.includes('heart') || lower.includes('cardiac') || lower.includes('cardio')) {
        specialty = 'Cardiology / Heart';
    } else if (lower.includes('maternity') || lower.includes('mother') || lower.includes('child') || lower.includes('shishu') || lower.includes('women')) {
        specialty = 'Maternity & Pediatrics';
    } else if (lower.includes('ortho') || lower.includes('bone') || lower.includes('joint')) {
        specialty = 'Orthopedics';
    } else if (lower.includes('dental')) {
        specialty = 'Dental Care';
    } else if (lower.includes('cancer') || lower.includes('oncolog')) {
        specialty = 'Oncology';
    } else if (lower.includes('trauma') || lower.includes('emergency') || lower.includes('aiims') || lower.includes('medical college')) {
        specialty = 'Trauma & Multi-Specialty';
    } else {
        specialty = sizeCategory === 'MAJOR' ? 'Multi-Specialty / General' : 'General Practice / OPD';
    }

    const opType = (tags['operator:type'] || '').toLowerCase();
    const isGovt = opType === 'government' || opType === 'public' ||
        /\b(govt|government|civil|district|aiims|esic|cghs|phc|chc|sms|safdarjung|igmc|kmc|medical college)\b/i.test(name);
    const ownership = isGovt ? 'Government' : (tags.operator ? tags.operator : 'Private / Trust');

    const emergencyStatus = (tags.emergency === 'yes' || tags.opening_hours === '24/7' || sizeCategory === 'MAJOR')
        ? '24×7 Emergency'
        : 'OPD / Day Clinic';

    const phone = (tags.phone || tags['contact:phone'] || tags['contact:mobile'] || '').split(';')[0].trim();
    const beds = tags.beds ? `${tags.beds} Beds` : '';

    return { specialty, ownership, isGovt, emergencyStatus, phone, beds };
}

function formatNominatimAddress(item, sectorLabel) {
    const a = item.address || {};
    const streetLine = [a.house_number, a.road || a.pedestrian || a.residential || a.footway].filter(Boolean).join(' ').trim();
    const parts = [
        streetLine,
        a.neighbourhood || a.quarter,
        a.suburb || a.city_district || a.locality,
        a.city || a.town || a.village,
        a.state_district,
        a.state,
        a.postcode
    ].filter(Boolean);

    const deduped = [];
    const seen = new Set();
    parts.forEach(p => {
        const clean = String(p).replace(/\s+/g, ' ').trim();
        if (clean && !seen.has(clean.toLowerCase())) {
            seen.add(clean.toLowerCase());
            deduped.push(clean);
        }
    });

    if (deduped.length > 0) return deduped.join(', ');
    if (item.display_name) return item.display_name.split(',').slice(1, 5).map(s => s.trim()).filter(Boolean).join(', ');
    return sectorLabel || 'India';
}

function classifyFacility(tags = {}, name = '') {
    const amenity = (tags.amenity || '').toLowerCase();
    const healthcare = (tags.healthcare || '').toLowerCase();
    const building = (tags.building || '').toLowerCase();
    const lowerName = (name || '').toLowerCase();

    const majorKeywords = ['hospital', 'medical college', 'aiims', 'institute', 'nursing home', 'multispecialty', 'multi-specialty', 'trauma', 'civil', 'district', 'memorial', 'charitable', 'sanatorium', 'maternity', 'medicity', 'apollo', 'fortis', 'max ', 'manipal', 'narayana', 'medanta', 'sms'];
    const smallKeywords = ['clinic', 'phc', 'chc', 'dispensary', 'sub center', 'sub-centre', 'health centre', 'health center', 'polyclinic', 'doctor', 'dental', 'diagnostic', 'pathology'];

    const isExplicitMajor = amenity === 'hospital' || healthcare === 'hospital' || building === 'hospital' ||
        majorKeywords.some(k => lowerName.includes(k));
    const isExplicitSmall = amenity === 'clinic' || amenity === 'doctors' ||
        ['clinic', 'centre', 'doctor', 'nursing_home'].includes(healthcare) ||
        smallKeywords.some(k => lowerName.includes(k));

    if (isExplicitMajor && !smallKeywords.some(k => lowerName.includes(k) && !lowerName.includes('hospital'))) {
        return { sizeCategory: 'MAJOR', facilityLabel: 'Major Hospital', isClinic: false };
    }
    if (isExplicitSmall) {
        return { sizeCategory: 'SMALL', facilityLabel: amenity === 'doctors' ? 'Local Doctor / Clinic' : 'Clinic / Small Hospital', isClinic: true };
    }
    return { sizeCategory: 'MAJOR', facilityLabel: 'Major Hospital', isClinic: false };
}

function deduplicateFacilities(list, originLatLng) {
    const sorted = [...list].sort((a, b) => {
        // Prefer named facilities with non-generic names and richer addresses
        const aScore = (a.isUnnamed ? 0 : 10) + (a.needsReverseAddress ? 0 : 3) + (a.sizeCategory === 'MAJOR' ? 2 : 0);
        const bScore = (b.isUnnamed ? 0 : 10) + (b.needsReverseAddress ? 0 : 3) + (b.sizeCategory === 'MAJOR' ? 2 : 0);
        if (bScore !== aScore) return bScore - aScore;
        return distanceKm(originLatLng, [a.lat, a.lng]) - distanceKm(originLatLng, [b.lat, b.lng]);
    });

    const kept = [];
    for (const item of sorted) {
        const normName = (item.name || '').toLowerCase().replace(/[^a-z0-9]/g, '');
        const dup = kept.find(k => {
            const d = distanceKm([k.lat, k.lng], [item.lat, item.lng]);
            if (d < 0.04) return true; // within 40m
            const kNorm = (k.name || '').toLowerCase().replace(/[^a-z0-9]/g, '');
            return d < 0.25 && normName && kNorm && (normName === kNorm);
        });
        if (!dup) kept.push(item);
    }

    // Sort final list by nearest distance from active sector center / drone
    return kept
        .sort((a, b) => distanceKm(originLatLng, [a.lat, a.lng]) - distanceKm(originLatLng, [b.lat, b.lng]))
        .slice(0, 150);
}

async function reverseGeocodeSingleHospital(h) {
    if (!h || !h.needsReverseAddress) return;
    try {
        const res = await fetch(`https://nominatim.openstreetmap.org/reverse?format=jsonv2&lat=${h.lat}&lon=${h.lng}&zoom=17&addressdetails=1`);
        if (!res.ok) return;
        const data = await res.json();
        if (data && data.display_name) {
            const a = data.address || {};
            const parts = [
                a.road || a.pedestrian || a.residential,
                a.suburb || a.neighbourhood || a.village || a.town,
                a.city || a.state_district || a.county,
                a.state,
                a.postcode
            ].filter(Boolean);

            const deduped = [];
            const seen = new Set();
            parts.forEach(p => {
                if (!seen.has(p.toLowerCase())) {
                    seen.add(p.toLowerCase());
                    deduped.push(p);
                }
            });

            h.address = deduped.length > 0 ? deduped.join(', ') : data.display_name;
            h.needsReverseAddress = false;
            renderHospitalDirectory();
            updateHospitalMarkerText(h);
        }
    } catch (e) { /* ignore network errors */ }
}

let activeEnrichToken = 0;

async function enrichHospitalAddresses(hospitals) {
    const token = ++activeEnrichToken;
    const targets = hospitals.filter(h => h.needsReverseAddress).slice(0, 14);

    for (const h of targets) {
        if (token !== activeEnrichToken) return;
        await reverseGeocodeSingleHospital(h);
        await new Promise(r => setTimeout(r, 1100));
    }
}

function updateHospitalMarkerText(h) {
    const marker = hospitalMarkers.find(m => m._hospitalRef === h);
    if (!marker) return;

    const coldLabel = h.isColdStorage ? `<br><span style="color:#38bdf8;font-weight:700;">❄️ Cold-Storage Hub (2–6°C)</span>` : '';
    const divTag = (state.coldDiverted && state.divertHub && state.divertHub.name === h.name)
        ? `<br><span style="color:#f59e0b;font-weight:800;">⚠️ ACTIVE COLD DIVERSION TARGET</span>` : '';
    const addrLine = h.address || state.currentSectorLabel || 'India';
    const shortAddr = addrLine.length > 54 ? addrLine.slice(0, 51) + '...' : addrLine;
    const prefix = h.isColdStorage ? '❄️ ' : (h.sizeCategory === 'SMALL' ? '🩺 ' : '🏥 ');
    const specLine = h.specialty ? `<br><span style="color:#93c5fd;">🩺 ${escapeHtml(h.specialty)} • ${escapeHtml(h.emergencyStatus || '24×7')}</span>` : '';
    const ownerLine = h.ownership ? `<br><span style="color:#6ee7b7;">🏛️ ${escapeHtml(h.ownership)}${h.beds ? ' • ' + escapeHtml(h.beds) : ''}</span>` : '';
    const phoneLine = h.phone ? `<br><span style="color:#fde68a;">📞 ${escapeHtml(h.phone)}</span>` : '';

    marker.setPopupContent(
        `<b>${prefix}${escapeHtml(h.name)}</b><br>` +
        `<span style="color:#cbd5e1;">📍 ${escapeHtml(addrLine)}</span>` +
        `${specLine}${ownerLine}${phoneLine}${coldLabel}${divTag}<br>` +
        `<small style="color:#94a3b8">${h.lat.toFixed(4)}, ${h.lng.toFixed(4)}</small><br>` +
        `<button type="button" onclick="window.openHospitalInGoogleMaps('${escapeHtml(h.name)}','${escapeHtml(addrLine)}',${h.lat},${h.lng})" style="margin-top:5px;background:#10b981;color:#042f2e;border:none;border-radius:4px;padding:3px 8px;font-size:11px;font-weight:800;cursor:pointer;">🗺️ Google Maps Preview</button>`
    );

    if (marker.getTooltip()) {
        marker.setTooltipContent(
            `<span class="hospital-label-name">${prefix}${escapeHtml(h.name)}</span>` +
            `<span class="hospital-label-addr">📍 ${escapeHtml(shortAddr)}</span>`
        );
    }
}

function renderHospitalDirectory() {
    if (!hospitalDirectoryList || !hospitalCountBadge) return;
    const filterTerm = (hospitalFilterInput ? hospitalFilterInput.value : '').trim().toLowerCase();
    const typeFilter = state.hospitalFilterType || 'ALL';

    const sorted = [...state.hospitals].sort((a, b) =>
        distanceKm(state.droneLatLng, [a.lat, a.lng]) - distanceKm(state.droneLatLng, [b.lat, b.lng])
    );

    const filtered = sorted.filter(h => {
        if (typeFilter === 'MAJOR' && h.sizeCategory !== 'MAJOR') return false;
        if (typeFilter === 'SMALL' && h.sizeCategory !== 'SMALL') return false;
        if (!filterTerm) return true;
        return (h.name || '').toLowerCase().includes(filterTerm) ||
               (h.address || '').toLowerCase().includes(filterTerm) ||
               (h.specialty || '').toLowerCase().includes(filterTerm) ||
               (h.ownership || '').toLowerCase().includes(filterTerm) ||
               (h.facilityLabel || '').toLowerCase().includes(filterTerm);
    });

    const majorCount = state.hospitals.filter(h => h.sizeCategory === 'MAJOR').length;
    const smallCount = state.hospitals.filter(h => h.sizeCategory === 'SMALL').length;
    hospitalCountBadge.textContent = `${state.hospitals.length} (${majorCount}M / ${smallCount}S)`;

    if (filtered.length === 0) {
        hospitalDirectoryList.innerHTML = `<div class="empty-history">NO MATCHING HOSPITALS IN SECTOR</div>`;
        return;
    }

    hospitalDirectoryList.innerHTML = '';
    const droneSpd = getCurrentDroneSpeed();
    filtered.forEach(h => {
        const dist = distanceKm(state.droneLatLng, [h.lat, h.lng]);
        const etaSec = Math.max(10, Math.round((dist / droneSpd) * 3600));
        const isSelected = state.finalTargetLatLng &&
            Math.abs(state.finalTargetLatLng[0] - h.lat) < 0.0002 &&
            Math.abs(state.finalTargetLatLng[1] - h.lng) < 0.0002;

        const iconGlyph = h.isColdStorage ? '❄️' : (h.sizeCategory === 'SMALL' ? '🩺' : '🏥');
        const sizeChipClass = h.sizeCategory === 'MAJOR' ? 'hchip-major' : 'hchip-small';
        const card = document.createElement('div');
        card.className = `hospital-dir-card ${isSelected ? 'selected' : ''}`;
        card.innerHTML = `
            <div class="hdir-top">
                <span class="hdir-name">${iconGlyph} ${escapeHtml(h.name)}</span>
                <span class="hdir-dist">${dist.toFixed(2)} km • ${formatDuration(etaSec)}</span>
            </div>
            <div class="hdir-addr">📍 ${escapeHtml(h.address || state.currentSectorLabel || 'India')}</div>
            <div class="hdir-chips">
                <span class="hchip ${sizeChipClass}">${escapeHtml(h.facilityLabel || 'Hospital')}</span>
                <span class="hchip">${escapeHtml(h.specialty || 'General')}</span>
                ${h.emergencyStatus && h.emergencyStatus.includes('24') ? `<span class="hchip hchip-emerg">🚨 24×7</span>` : ''}
                ${h.isGovt ? `<span class="hchip hchip-govt">🏛️ Govt</span>` : ''}
                ${h.isColdStorage ? `<span class="hchip hchip-cold">❄️ Cold-Storage</span>` : ''}
                ${h.beds ? `<span class="hchip">🛏️ ${escapeHtml(h.beds)}</span>` : ''}
            </div>
            <div class="hdir-meta">
                <span>${h.phone ? '📞 ' + escapeHtml(h.phone) : escapeHtml(h.ownership || 'Medical Hub')}</span>
                <button type="button" class="btn-hcard-gmaps">🗺️ Maps</button>
            </div>
        `;
        const gmapsBtn = card.querySelector('.btn-hcard-gmaps');
        if (gmapsBtn) {
            gmapsBtn.addEventListener('click', (ev) => {
                ev.stopPropagation();
                openGoogleMapsPreview({
                    title: h.name,
                    subtitle: h.address || state.currentSectorLabel,
                    query: `${h.name}, ${h.address || state.currentSectorLabel || 'India'}`,
                    lat: h.lat,
                    lng: h.lng
                });
            });
        }
        card.addEventListener('click', () => {
            if (h.needsReverseAddress) reverseGeocodeSingleHospital(h);
            if (!state.playing && !state.awaitingOtpRelease) {
                setTargetPoint(h.lat, h.lng, h.name, { isHospital: true });
                if (map) map.panTo([h.lat, h.lng], { animate: true });
            }
        });
        hospitalDirectoryList.appendChild(card);
    });
}

// Initialize Map
function initMap() {
    map = L.map('map', { zoomControl: true, attributionControl: false }).setView(state.centerLatLng, 15);

    L.tileLayer('https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}', {
        maxZoom: 19
    }).addTo(map);

    trailPolyline = L.polyline([], { color: '#10b981', weight: 4, opacity: 0.85 }).addTo(map);
    predictedPolyline = L.polyline([], { color: '#3b82f6', weight: 3, opacity: 0.65, dashArray: '5, 10' }).addTo(map);
    relayLeg1Polyline = L.polyline([], { color: '#38bdf8', weight: 3, opacity: 0.85, dashArray: '6, 8' }).addTo(map);
    relayLeg2Polyline = L.polyline([], { color: '#a855f7', weight: 3, opacity: 0.85, dashArray: '6, 8' }).addTo(map);
    reroutePolyline = L.polyline([], { color: '#f59e0b', weight: 4, opacity: 0.9, dashArray: '8, 6' }).addTo(map);
    utmCorridorPolyline = L.polyline([], { color: '#22d3ee', weight: 4, opacity: 0.9, dashArray: '10, 6' }).addTo(map);

    map.on('mousemove', function (e) {
        if (state.playing) {
            reticle.classList.add('hidden');
            return;
        }
        reticle.classList.remove('hidden');
        const point = map.latLngToContainerPoint(e.latlng);
        reticle.style.left = point.x + 'px';
        reticle.style.top = point.y + 'px';
        reticle.querySelector('.reticle-label').textContent = `GPS: (${e.latlng.lat.toFixed(4)}, ${e.latlng.lng.toFixed(4)})`;
    });

    map.on('mouseout', () => reticle.classList.add('hidden'));

    map.on('click', function (e) {
        if (state.playing || state.awaitingOtpRelease) return;
        setTargetPoint(e.latlng.lat, e.latlng.lng);
    });
}

function setTargetPoint(lat, lng, customLabel = null, opts = {}) {
    state.finalTargetLatLng = [lat, lng];
    state.targetLatLng = [lat, lng];
    state.coldDiverted = false;
    state.divertHub = null;
    state.otpVerified = false;
    state.awaitingOtpRelease = false;

    if (opts.isPatientPin) {
        state.patientSosPin = [lat, lng];
        state.aedMode = true;
    } else if (!state.currentCargo?.isAed) {
        state.patientSosPin = null;
        state.aedMode = false;
    } else {
        // When Emergency AED is selected and user clicks map directly, treat as patient SOS GPS pin
        state.patientSosPin = opts.isHospital ? null : [lat, lng];
    }

    inputLat.value = lat.toFixed(5);
    inputLng.value = lng.toFixed(5);

    const targetName = customLabel || (state.patientSosPin ? `Patient SOS Pin (${lat.toFixed(4)}, ${lng.toFixed(4)})` : `Sector (${lat.toFixed(4)}, ${lng.toFixed(4)})`);
    setLog(`Target Locked: ${targetName}`, "green");
    logMissionEvent("TARGET", `Locked ${targetName}`);
    speak(state.patientSosPin ? "Patient SOS GPS pin locked for AED dispatch." : "Sector locked. Awaiting launch authorization.");

    configureRoutePaths();
    updateAedUI();
    updateGeofenceStatus();
    updateImpactMetrics();
    renderHospitalDirectory();
    renderMapObjects();
}

function configureRoutePaths() {
    reroutePolyline.setLatLngs([]);
    if (utmCorridorPolyline) utmCorridorPolyline.setLatLngs([]);
    if (!state.finalTargetLatLng) {
        predictedPolyline.setLatLngs([]);
        relayLeg1Polyline.setLatLngs([]);
        relayLeg2Polyline.setLatLngs([]);
        state.relayHub = null;
        updateRelayUI();
        return;
    }

    if (state.utmConflictActive && state.utmWaypoint) {
        state.targetLatLng = [...state.utmWaypoint];
        predictedPolyline.setLatLngs([]);
        relayLeg1Polyline.setLatLngs([]);
        relayLeg2Polyline.setLatLngs([]);
        if (utmCorridorPolyline) {
            utmCorridorPolyline.setLatLngs([state.droneLatLng, state.utmWaypoint, state.finalTargetLatLng]);
        }
        updateRelayUI();
        updateDeliveryGeofenceCircle();
        return;
    }

    if (state.relayMode && !state.coldDiverted) {
        const hub = selectRelayHub(state.droneLatLng, state.finalTargetLatLng);
        state.relayHub = hub;

        if (!state.playing || state.relayStage === 'DIRECT' || state.relayStage === 'LEG_1') {
            state.relayStage = 'LEG_1';
            state.targetLatLng = [hub.lat, hub.lng];
            relayLeg1Polyline.setLatLngs([state.droneLatLng, [hub.lat, hub.lng]]);
            relayLeg2Polyline.setLatLngs([[hub.lat, hub.lng], state.finalTargetLatLng]);
            predictedPolyline.setLatLngs([]);
        } else if (state.relayStage === 'LEG_2') {
            state.targetLatLng = [...state.finalTargetLatLng];
            relayLeg1Polyline.setLatLngs([]);
            relayLeg2Polyline.setLatLngs([state.droneLatLng, state.finalTargetLatLng]);
            predictedPolyline.setLatLngs([]);
        }
    } else {
        state.relayStage = 'DIRECT';
        state.relayHub = null;
        state.targetLatLng = [...state.finalTargetLatLng];
        relayLeg1Polyline.setLatLngs([]);
        relayLeg2Polyline.setLatLngs([]);

        if (state.coldDiverted) {
            predictedPolyline.setLatLngs([]);
            reroutePolyline.setLatLngs([state.droneLatLng, state.targetLatLng]);
        } else {
            predictedPolyline.setLatLngs([state.droneLatLng, state.targetLatLng]);
        }
    }

    updateRelayUI();
    updateDeliveryGeofenceCircle();
}

function selectRelayHub(origin, dest) {
    const midLat = (origin[0] + dest[0]) / 2;
    const midLng = (origin[1] + dest[1]) / 2;
    const midPoint = [midLat, midLng];
    const totalDirectKm = distanceKm(origin, dest);

    // Prefer an existing hospital/clinic near the midpoint that isn't right on top of start or destination
    let best = null;
    let bestScore = Infinity;

    state.hospitals.forEach(h => {
        const pt = [h.lat, h.lng];
        const dOrigin = distanceKm(origin, pt);
        const dDest = distanceKm(pt, dest);
        if (totalDirectKm > 0.3 && (dOrigin < 0.12 || dDest < 0.12)) return;
        const dMid = distanceKm(midPoint, pt);
        if (dMid < bestScore) {
            bestScore = dMid;
            best = h;
        }
    });

    // If no existing facility lies near the midpoint, synthesize an intermediate mobile clinic relay pad
    if (!best || (totalDirectKm > 0.5 && bestScore > totalDirectKm * 0.65)) {
        return {
            lat: midLat + 0.0004,
            lng: midLng - 0.0004,
            name: "Mobile Clinic Relay Hub",
            isColdStorage: true,
            isSyntheticRelay: true
        };
    }

    return best;
}

function updateDeliveryGeofenceCircle() {
    if (deliveryGeofenceCircle) {
        map.removeLayer(deliveryGeofenceCircle);
        deliveryGeofenceCircle = null;
    }
    if (tetherPrecisionCircle) {
        map.removeLayer(tetherPrecisionCircle);
        tetherPrecisionCircle = null;
    }
    if (!state.finalTargetLatLng || !map) return;

    const color = state.insideDeliveryGeofence ? '#10b981' : '#38bdf8';
    deliveryGeofenceCircle = L.circle(state.finalTargetLatLng, {
        radius: DELIVERY_GEOFENCE_RADIUS_M,
        color: color,
        fillColor: color,
        fillOpacity: state.insideDeliveryGeofence ? 0.22 : 0.10,
        weight: 2,
        dashArray: state.insideDeliveryGeofence ? null : '5, 5'
    }).addTo(map);

    if (state.deliveryMode === 'TETHER') {
        tetherPrecisionCircle = L.circle(state.finalTargetLatLng, {
            radius: 14,
            color: '#22d3ee',
            fillColor: '#22d3ee',
            fillOpacity: 0.35,
            weight: 2
        }).addTo(map);
    }
}

async function searchCity() {
    const query = citySearchInput.value;
    if (!query) return;
    setLog(`Satellite Uplink: Searching for ${query}...`, "yellow");

    try {
        const response = await fetch(`https://nominatim.openstreetmap.org/search?format=json&q=${encodeURIComponent(query + ", India")}`);
        const data = await response.json();
        if (data && data.length > 0) {
            const lat = parseFloat(data[0].lat);
            const lon = parseFloat(data[0].lon);
            state.currentSectorLabel = data[0].display_name
                ? data[0].display_name.split(',').slice(0, 3).map(s => s.trim()).join(', ')
                : `${query}, India`;
            state.centerLatLng = [lat, lon];
            state.droneLatLng = [lat, lon];
            state.targetLatLng = null;
            state.finalTargetLatLng = null;
            state.patientSosPin = null;
            state.aedMode = false;
            state.coldDiverted = false;
            state.utmConflictActive = false;
            state.predictedPath = [];
            state.flightPath = [[lat, lon]];
            trailPolyline.setLatLngs([]);
            predictedPolyline.setLatLngs([]);
            relayLeg1Polyline.setLatLngs([]);
            relayLeg2Polyline.setLatLngs([]);
            reroutePolyline.setLatLngs([]);
            if (utmCorridorPolyline) utmCorridorPolyline.setLatLngs([]);
            clearUtmConflictLayers();
            inputLat.value = '';
            inputLng.value = '';
            map.flyTo(state.centerLatLng, 14, { duration: 1.8 });
            setLog(`Sector Found: Scanning all Hospitals & Clinics across ${query}...`, "green");
            updateAedUI();
            updateUtmUI();
            updateGeofenceStatus();
            updateImpactMetrics();
            renderMapObjects();
            setTimeout(() => {
                fetchRealHospitals(lat, lon);
                fetchRealWeather(lat, lon);
            }, 1200);
        } else {
            setLog("Satellite Error: Region Not Found in Database.", "red");
        }
    } catch (e) {
        setLog("Comms Link Error: Search Unavailable.", "red");
    }
}

async function fetchRealWeather(lat, lng) {
    try {
        const res = await fetch(`https://api.open-meteo.com/v1/forecast?latitude=${lat}&longitude=${lng}&current=weather_code,wind_speed_10m,temperature_2m`);
        const data = await res.json();

        const code = data.current.weather_code;
        const wind = data.current.wind_speed_10m;
        state.temp = data.current.temperature_2m;

        if (code >= 61 && code <= 99) {
            state.weather = 'STORM';
        } else if (wind > 20 || [45, 48].includes(code)) {
            state.weather = 'WIND';
        } else {
            state.weather = 'CLEAR';
        }

        updateWeatherUI();
        updateImpactMetrics();
    } catch (e) {
        state.weather = 'CLEAR';
        updateWeatherUI();
        updateImpactMetrics();
    }
}

function updateWeatherUI() {
    weatherBadge.className = `metric-badge-v weather-${state.weather.toLowerCase()}`;
    const tempStr = state.temp !== undefined ? ` | <b>${Math.round(state.temp)}°C</b>` : '';
    weatherBadge.innerHTML = `🛰️ ${state.weather}${tempStr}`;

    if (state.weather === 'STORM' || state.weather === 'WIND') {
        weatherOverlay.classList.remove('hidden');
        weatherOverlay.className = state.weather === 'STORM'
            ? 'weather-effect-overlay weather-rain'
            : 'weather-effect-overlay';
    } else {
        weatherOverlay.classList.add('hidden');
    }
}

function annotateColdStorageHubs(facilities, lat, lng) {
    if (!facilities || facilities.length === 0) return [];
    let coldCount = 0;
    const annotated = facilities.map((h, i) => {
        const isCold = h.isClinic || i % 2 === 0;
        if (isCold) coldCount++;
        return { ...h, isColdStorage: isCold };
    });
    if (coldCount === 0 && annotated.length > 0) {
        annotated[0].isColdStorage = true;
    }
    return annotated;
}

let activeHospitalScanToken = 0;

function applyHospitalDataset(rawList, lat, lng, isFinal = true) {
    const deduped = deduplicateFacilities(rawList, [lat, lng]);
    state.hospitals = annotateColdStorageHubs(deduped, lat, lng);
    const majorCount = state.hospitals.filter(h => h.sizeCategory === 'MAJOR').length;
    const smallCount = state.hospitals.filter(h => h.sizeCategory === 'SMALL').length;

    hazardBadge.innerHTML = `🏪 Facilities Found: <b>${state.hospitals.length}</b> (${majorCount}M/${smallCount}S)`;
    setLog(
        isFinal
            ? `Grid Scan Complete: ${majorCount} Major Hospitals & ${smallCount} Clinics Loaded with Full Details.`
            : `Scanning Sector: ${majorCount} Major Hospitals & ${smallCount} Clinics Found...`,
        "green"
    );

    if (state.obstacles.length === 0) {
        generateObstacles(lat, lng);
    }
    renderHospitalDirectory();
    renderMapObjects();
}

async function fetchNominatimSupplement(cityQuery, lat, lng, scanToken, onBatch) {
    const sector = (cityQuery || state.currentSectorLabel || '').trim();
    if (!sector) return [];

    // Bounded viewbox (~35km) helps Nominatim focus on the searched Indian city/district
    const viewbox = `${(lng - 0.25).toFixed(4)},${(lat + 0.25).toFixed(4)},${(lng + 0.25).toFixed(4)},${(lat - 0.25).toFixed(4)}`;
    const queries = [
        { q: `hospital in ${sector}, India`, forceCat: 'MAJOR' },
        { q: `clinic in ${sector}, India`, forceCat: 'SMALL' },
        { q: `nursing home in ${sector}, India`, forceCat: 'MAJOR' }
    ];
    const results = [];

    for (let i = 0; i < queries.length; i++) {
        if (scanToken !== activeHospitalScanToken) return results;
        // Polite 1.15s delay so Nominatim's 1-req/sec limit never drops our hospital query
        await new Promise(r => setTimeout(r, 1150));
        if (scanToken !== activeHospitalScanToken) return results;

        const { q, forceCat } = queries[i];
        try {
            const url = `https://nominatim.openstreetmap.org/search?format=json&q=${encodeURIComponent(q)}&limit=40&addressdetails=1&extratags=1&viewbox=${viewbox}`;
            const res = await fetch(url);
            if (!res.ok) continue;
            const data = await res.json();
            if (!Array.isArray(data)) continue;

            data.forEach(item => {
                const elat = parseFloat(item.lat);
                const elng = parseFloat(item.lon);
                if (!elat || !elng) return;
                if (distanceKm([lat, lng], [elat, elng]) > 35) return;

                const namePart = (item.name || (item.display_name || '').split(',')[0] || '').trim();
                const displayName = namePart || 'Medical Center';
                const fullAddr = formatNominatimAddress(item, state.currentSectorLabel);
                const extra = item.extratags || {};
                const cls = classifyFacility({
                    amenity: item.type || (forceCat === 'SMALL' ? 'clinic' : 'hospital'),
                    healthcare: extra.healthcare || item.type,
                    ...extra
                }, displayName);

                // Ensure results from "hospital in ..." without clinic keywords stay MAJOR
                if (forceCat === 'MAJOR' && item.type === 'hospital') {
                    cls.sizeCategory = 'MAJOR';
                    cls.facilityLabel = 'Major Hospital';
                    cls.isClinic = false;
                }

                const details = extractFacilityDetails(extra, displayName, cls.sizeCategory);

                results.push({
                    lat: elat,
                    lng: elng,
                    name: displayName,
                    address: fullAddr,
                    needsReverseAddress: false,
                    isUnnamed: !namePart,
                    ...cls,
                    ...details
                });
            });

            if (typeof onBatch === 'function' && results.length > 0) {
                onBatch([...results]);
            }
        } catch (e) { /* ignore single query failure */ }
    }
    return results;
}

async function fetchOverpassFast(lat, lng) {
    const query = `[out:json][timeout:12];(node["amenity"="hospital"](around:7000,${lat},${lng});way["amenity"="hospital"](around:7000,${lat},${lng});node["amenity"="clinic"](around:5000,${lat},${lng});way["amenity"="clinic"](around:5000,${lat},${lng}););out center tags 120;`;
    const url = `https://overpass-api.de/api/interpreter?data=${encodeURIComponent(query)}`;
    const controller = typeof AbortController !== 'undefined' ? new AbortController() : null;
    const timer = controller ? setTimeout(() => controller.abort(), 10000) : null;

    try {
        const res = await fetch(url, controller ? { signal: controller.signal } : undefined);
        if (!res.ok) return [];
        const data = await res.json();
        if (!Array.isArray(data?.elements)) return [];

        let idx = 0;
        return data.elements.map(e => {
            idx++;
            const elat = e.lat || (e.center && e.center.lat);
            const elng = e.lon || (e.center && e.center.lon);
            if (!elat || !elng) return null;
            const rawName = e.tags?.["name:en"] || e.tags?.name || e.tags?.["name:hi"] || "";
            const cls = classifyFacility(e.tags || {}, rawName);
            const displayName = rawName || (cls.sizeCategory === 'SMALL' ? `Local Clinic #${idx}` : `Hospital #${idx}`);
            const addrInfo = formatHospitalAddress(e.tags || {}, elat, elng, state.currentSectorLabel);
            const details = extractFacilityDetails(e.tags || {}, displayName, cls.sizeCategory);
            return {
                lat: elat,
                lng: elng,
                name: displayName,
                address: addrInfo.address,
                needsReverseAddress: addrInfo.needsReverseAddress,
                isUnnamed: !rawName,
                ...cls,
                ...details
            };
        }).filter(Boolean);
    } catch (e) {
        return [];
    } finally {
        if (timer) clearTimeout(timer);
    }
}

async function fetchRealHospitals(lat, lng) {
    const scanToken = ++activeHospitalScanToken;
    const cityQ = (citySearchInput && citySearchInput.value) ? citySearchInput.value : 'Shimla';
    let combinedPool = [];
    state.obstacles = [];

    const onProgressiveUpdate = (newItems) => {
        if (scanToken !== activeHospitalScanToken) return;
        combinedPool = combinedPool.concat(newItems);
        applyHospitalDataset(combinedPool, lat, lng, false);
    };

    try {
        const [overpassItems, nominatimItems] = await Promise.all([
            fetchOverpassFast(lat, lng).then(items => {
                if (items.length > 0) onProgressiveUpdate(items);
                return items;
            }),
            fetchNominatimSupplement(cityQ, lat, lng, scanToken, (batch) => {
                onProgressiveUpdate(batch);
            })
        ]);

        if (scanToken !== activeHospitalScanToken) return;

        let parsed = [...overpassItems, ...nominatimItems];
        if (parsed.length === 0) {
            setLog("No facilities detected via satellite. Generating local markers...", "yellow");
            const fallbackNames = [
                { name: "District Civil Hospital", sizeCategory: 'MAJOR', facilityLabel: 'Major Hospital', isClinic: false },
                { name: "Multi-Specialty Medical Center", sizeCategory: 'MAJOR', facilityLabel: 'Major Hospital', isClinic: false },
                { name: "Civil Cold-Storage Clinic", sizeCategory: 'SMALL', facilityLabel: 'Clinic / Small Hospital', isClinic: true },
                { name: "Primary Health Center (PHC)", sizeCategory: 'SMALL', facilityLabel: 'Clinic / Small Hospital', isClinic: true },
                { name: "Community Health Nursing Home", sizeCategory: 'SMALL', facilityLabel: 'Clinic / Small Hospital', isClinic: true }
            ];
            parsed = fallbackNames.map((item) => {
                const hlat = lat + (Math.random() - 0.5) * 0.015;
                const hlng = lng + (Math.random() - 0.5) * 0.015;
                const details = extractFacilityDetails({}, item.name, item.sizeCategory);
                return {
                    lat: hlat,
                    lng: hlng,
                    name: item.name,
                    address: `${item.name} Road, ${state.currentSectorLabel || 'India'}`,
                    needsReverseAddress: false,
                    isUnnamed: false,
                    ...item,
                    ...details
                };
            });
        }

        applyHospitalDataset(parsed, lat, lng, true);
        enrichHospitalAddresses(state.hospitals);
    } catch (e) {
        if (scanToken !== activeHospitalScanToken) return;
        setLog("Grid Scan Partially Failed. Using Local Backup Data.", "yellow");
        const fallbackNames = [
            { name: "Emergency Medical Center", sizeCategory: 'MAJOR', facilityLabel: 'Major Hospital', isClinic: false },
            { name: "District Cold-Storage Hub", sizeCategory: 'MAJOR', facilityLabel: 'Major Hospital', isClinic: false },
            { name: "Civil Hospital", sizeCategory: 'MAJOR', facilityLabel: 'Major Hospital', isClinic: false },
            { name: "Primary Health Clinic", sizeCategory: 'SMALL', facilityLabel: 'Clinic / Small Hospital', isClinic: true }
        ];
        const fallback = fallbackNames.map((item) => {
            const hlat = lat + (Math.random() - 0.5) * 0.012;
            const hlng = lng + (Math.random() - 0.5) * 0.012;
            const details = extractFacilityDetails({}, item.name, item.sizeCategory);
            return {
                lat: hlat,
                lng: hlng,
                name: item.name,
                address: `${item.name} Sector, ${state.currentSectorLabel || 'India'}`,
                needsReverseAddress: false,
                isUnnamed: false,
                ...item,
                ...details
            };
        });
        applyHospitalDataset(fallback, lat, lng, true);
    }
}

function generateObstacles(lat, lng) {
    state.obstacles = [];
    state.geofences = [];
    for (let i = 0; i < 25; i++) {
        const olat = lat + (Math.random() - 0.5) * 0.02;
        const olng = lng + (Math.random() - 0.5) * 0.02;
        state.obstacles.push({ lat: olat, lng: olng, type: Math.random() > 0.5 ? 'HOUSE' : 'MOUNTAIN' });
    }

    for (let i = 0; i < 2; i++) {
        const glat = lat + (Math.random() - 0.5) * 0.015;
        const glng = lng + (Math.random() - 0.5) * 0.015;
        const p = [
            [glat, glng],
            [glat + 0.003, glng + 0.001],
            [glat + 0.002, glng + 0.004],
            [glat - 0.001, glng + 0.003]
        ];
        state.geofences.push(p);
    }
}

function setLog(msg, type = '') {
    actionLog.textContent = msg;
    if (type === 'red') actionLog.style.color = 'var(--acc-red)';
    else if (type === 'green') actionLog.style.color = 'var(--acc-green)';
    else if (type === 'yellow') actionLog.style.color = '#facc15';
    else actionLog.style.color = '#fff';
}

// --- FEATURE 1: COLD-CHAIN TEMPERATURE MONITOR & AUTO-REROUTE ---
function findNearestColdStorageHub(fromLatLng) {
    const candidates = state.hospitals.filter(h => h.isColdStorage);
    const pool = candidates.length > 0 ? candidates : state.hospitals;
    if (pool.length === 0) {
        return {
            lat: fromLatLng[0] + 0.0035,
            lng: fromLatLng[1] + 0.0035,
            name: "Emergency Cold-Storage Hub",
            isColdStorage: true
        };
    }

    let nearest = pool[0];
    let minD = Infinity;
    pool.forEach(h => {
        const d = distanceKm(fromLatLng, [h.lat, h.lng]);
        // Prefer a distinct hub if drone is already standing right on top of one
        if (d < minD && d > 0.03) {
            minD = d;
            nearest = h;
        }
    });
    return nearest;
}

function updateColdChainUI() {
    const temp = state.payloadTemp;
    const isHot = temp > COLD_TEMP_MAX || temp < COLD_TEMP_MIN;
    coldchainTempVal.textContent = `${temp.toFixed(1)}°C`;

    // Scale 0°C to 12°C across 0% - 100%
    const pct = Math.max(4, Math.min(100, (temp / 12) * 100));
    coldchainBarFill.style.width = `${pct}%`;

    if (isHot) {
        coldchainTempVal.className = 'temp-readout text-red';
        coldchainBarFill.classList.add('hot');
        coldchainBox.classList.add('excursion');
        coldchainBadge.textContent = `ALERT >6°C`;
        coldchainBadge.className = 'mini-badge badge-red';
        coldchainDiversionNote.classList.remove('hidden');
        btnTempStabilize.classList.remove('hidden');

        impactColdPill.textContent = `🔥 ${temp.toFixed(1)}°C EXCURSION`;
        impactColdPill.className = 'hud-pill pill-red';
    } else {
        coldchainTempVal.className = 'temp-readout text-green';
        coldchainBarFill.classList.remove('hot');
        coldchainBox.classList.remove('excursion');
        coldchainBadge.textContent = '2–6°C SAFE';
        coldchainBadge.className = 'mini-badge badge-green';
        coldchainDiversionNote.classList.add('hidden');
        btnTempStabilize.classList.add('hidden');

        impactColdPill.textContent = `❄️ ${temp.toFixed(1)}°C COLD-CHAIN OK`;
        impactColdPill.className = 'hud-pill pill-green';
    }
}

function triggerTempSpike() {
    state.tempSpikeActive = true;
    state.payloadTemp = 7.6;

    const hub = findNearestColdStorageHub(state.droneLatLng);
    state.divertHub = hub;
    state.coldDiverted = true;

    // Cancel any pending relay handoff and divert directly to the nearest Cold-Storage Hub
    if (state.handoffTimeout) {
        clearTimeout(state.handoffTimeout);
        state.handoffTimeout = null;
    }
    state.handoffInProgress = false;
    relayHandoffBanner.classList.add('hidden');
    state.relayStage = 'DIRECT';

    state.finalTargetLatLng = [hub.lat, hub.lng];
    state.targetLatLng = [hub.lat, hub.lng];
    state.otpVerified = false;
    state.awaitingOtpRelease = false;

    inputLat.value = hub.lat.toFixed(5);
    inputLng.value = hub.lng.toFixed(5);

    configureRoutePaths();
    updateColdChainUI();
    updateGeofenceStatus();
    updateTelemetryUI();
    updateImpactMetrics();
    renderMapObjects();

    const remainKm = distanceKm(state.droneLatLng, state.targetLatLng);
    const etaSec = Math.ceil((remainKm / getCurrentDroneSpeed()) * 3600);
    const etaStr = formatDuration(etaSec);

    coldchainDiversionNote.textContent = `⚠️ ${state.payloadTemp.toFixed(1)}°C Excursion! Diverting to ${hub.name} (ETA ${etaStr})`;
    coldchainAlertTitle.textContent = `COLD-CHAIN EXCURSION (${state.payloadTemp.toFixed(1)}°C > 6°C)`;
    coldchainAlertDesc.textContent = `Auto-rerouted to nearest Cold-Storage Hub: ${hub.name} • Updated ETA ${etaStr}`;
    coldchainAlertBanner.classList.remove('hidden');

    statusBadge.textContent = "DIVERTED: COLD-CHAIN";
    statusBadge.classList.remove("hidden");

    if (state.aedMode && aedBystanderStatus) {
        aedBystanderStatus.textContent = "⚡ AED DELIVERED TO BYSTANDER — ADMINISTER HEART SHOCK NOW!";
        aedBystanderStatus.style.color = '#6ee7b7';
        aedSurvivalTag.textContent = "SHOCK READY ✓";
    }

    const actionVerb = state.playing ? "Active drone auto-diverted" : "Planned route auto-diverted";
    setLog(`COLD-CHAIN ALERT (7.6°C): ${actionVerb} to ${hub.name} | ETA ${etaStr}`, "red");
    logMissionEvent("COLD-CHAIN", `Temp spike ${state.payloadTemp.toFixed(1)}°C > 6°C. Auto-rerouted to ${hub.name} (ETA ${etaStr})`);
    speak("Warning. Cold chain temperature exceeded 6 degrees. Auto rerouting to nearest cold storage hub.");
}

function stabilizeColdChain() {
    state.tempSpikeActive = false;
    state.payloadTemp = COLD_TEMP_NOMINAL;
    coldchainAlertBanner.classList.add('hidden');
    updateColdChainUI();
    setLog("Active cooling restored. Payload box stabilized at 3.8°C.", "green");
    logMissionEvent("COLD-CHAIN", "Active cooling restored to 3.8°C");
}

btnTempSpike.addEventListener('click', triggerTempSpike);
btnTempStabilize.addEventListener('click', stabilizeColdChain);

// --- FEATURE 2: RELAY-HOP ROUTING UI & FLEET STATUS ---
function updateRelayUI() {
    if (!state.relayMode) {
        relayModeBadge.textContent = "DIRECT";
        relayModeBadge.className = "mini-badge badge-muted";
        relayHandoffStatus.textContent = state.coldDiverted ? "DIVERTED (COLD)" : "STANDBY (DIRECT)";
        relayHandoffStatus.style.color = state.coldDiverted ? "#fca5a5" : "#94a3b8";
        relayHubNameEl.textContent = "Direct Flight";
    } else {
        relayModeBadge.textContent = "RELAY-HOP";
        relayModeBadge.className = "mini-badge badge-blue";
        relayHubNameEl.textContent = state.relayHub ? state.relayHub.name : "Auto-Select";

        const stageLabels = {
            DIRECT: "READY (2-HOP)",
            LEG_1: "LEG 1: SR-ALPHA",
            HANDOFF: "HANDOFF AT HUB...",
            LEG_2: "LEG 2: SR-BETA",
            COMPLETE: "RELAY COMPLETE"
        };
        relayHandoffStatus.textContent = stageLabels[state.relayStage] || "READY";
        relayHandoffStatus.style.color = state.relayStage === 'HANDOFF' ? '#facc15' :
            (state.relayStage === 'LEG_2' || state.relayStage === 'COMPLETE' ? '#c084fc' : '#38bdf8');
    }

    const total = state.leg1Dist + state.leg2Dist;
    if (state.relayMode || total > 0) {
        const displayTotal = state.relayMode ? total : state.totalDistance;
        relayDistanceVal.textContent = state.relayMode
            ? `L1:${state.leg1Dist.toFixed(2)} + L2:${state.leg2Dist.toFixed(2)} = ${displayTotal.toFixed(2)} km`
            : `${state.totalDistance.toFixed(2)} km (Direct)`;
    } else {
        relayDistanceVal.textContent = `${state.totalDistance.toFixed(2)} km (Total)`;
    }

    // Update Fleet Cards Highlight
    if (state.relayMode && (state.relayStage === 'LEG_2' || state.relayStage === 'COMPLETE')) {
        fleetAlpha.classList.remove('active-fleet');
        fleetBeta.classList.add('active-fleet');
        fleetAlphaStatus.textContent = "Docked at Hub";
        fleetAlphaStatus.className = "f-status text-blue";
        fleetBetaStatus.textContent = state.relayStage === 'COMPLETE' ? "Mission Complete" : "Online • Leg 2 Active";
        fleetBetaStatus.className = "f-status text-green";
    } else if (state.relayMode && state.relayStage === 'HANDOFF') {
        fleetAlphaStatus.textContent = "Transferring Cargo";
        fleetBetaStatus.textContent = "Receiving Cargo...";
    } else {
        fleetAlpha.classList.add('active-fleet');
        fleetBeta.classList.remove('active-fleet');
        fleetAlphaStatus.textContent = state.playing ? "Online • In-Flight" : "Online • Primary";
        fleetAlphaStatus.className = "f-status text-green";
        fleetBetaStatus.textContent = state.relayMode ? "Standby at Relay Hub" : "Patrol";
        fleetBetaStatus.className = "f-status text-blue";
    }
}

toggleRelayHop.addEventListener('change', () => {
    state.relayMode = toggleRelayHop.checked;
    if (state.relayMode && state.coldDiverted) {
        state.coldDiverted = false;
        coldchainAlertBanner.classList.add('hidden');
    }
    if (state.relayMode) {
        state.relayStage = 'LEG_1';
        logMissionEvent("RELAY-HOP", "Relay-Hop Range Extension enabled (SR-ALPHA -> SR-BETA)");
        setLog("Relay-Hop Routing Enabled: SR-ALPHA will hand off at intermediate hub to SR-BETA.", "yellow");
    } else {
        state.relayStage = 'DIRECT';
        logMissionEvent("RELAY-HOP", "Switched to Direct Single-Drone Routing");
        setLog("Relay-Hop Disabled: Direct single-drone flight active.", "green");
    }
    configureRoutePaths();
    updateImpactMetrics();
    renderMapObjects();
});

// --- FEATURE 3: GEOFENCE + 4-DIGIT RECEIVER OTP PAYLOAD LOCK ---
function generateNewOtp() {
    const code = Math.floor(1000 + Math.random() * 9000).toString();
    state.deliveryOtp = code;
    renderOtpDisplay();
    logMissionEvent("SECURITY", `Generated new 4-digit Receiver OTP (${code})`);
}

function renderOtpDisplay() {
    otpCodeDisplay.textContent = state.otpRevealed ? state.deliveryOtp : '••••';
    otpModalCodeHint.textContent = state.deliveryOtp;
}

function updateGeofenceStatus() {
    if (!state.finalTargetLatLng) {
        state.insideDeliveryGeofence = false;
        geofenceLockBadge.textContent = "LOCKED";
        geofenceLockBadge.className = "mini-badge badge-amber";
        geofenceStatusBox.classList.remove('unlocked');
        geofenceIcon.textContent = "🔒";
        geofenceStatusText.textContent = "Locked Outside Geofence";
        geofenceDistanceText.textContent = `Destination radius: ${DELIVERY_GEOFENCE_RADIUS_M}m • No target locked`;
        btnVerifyOtp.disabled = true;
        btnAutofillOtp.classList.add('hidden');
        impactGeofencePill.textContent = "🔒 LOCKED OUTSIDE GEOFENCE";
        impactGeofencePill.className = "hud-pill pill-amber";
        updateDeliveryGeofenceCircle();
        return;
    }

    const distMeters = Math.round(distanceKm(state.droneLatLng, state.finalTargetLatLng) * 1000);
    const wasInside = state.insideDeliveryGeofence;
    state.insideDeliveryGeofence = distMeters <= DELIVERY_GEOFENCE_RADIUS_M;

    if (state.insideDeliveryGeofence) {
        geofenceLockBadge.textContent = state.otpVerified ? "RELEASED" : "UNLOCKED";
        geofenceLockBadge.className = "mini-badge badge-green";
        geofenceStatusBox.classList.add('unlocked');
        geofenceIcon.textContent = "🔓";
        geofenceStatusText.textContent = "Unlocked at Destination";
        geofenceDistanceText.textContent = `Inside ${DELIVERY_GEOFENCE_RADIUS_M}m geofence (${distMeters}m from pad)`;
        btnVerifyOtp.disabled = state.otpVerified;
        if (!state.otpVerified) btnAutofillOtp.classList.remove('hidden');

        impactGeofencePill.textContent = state.otpVerified ? "✅ PAYLOAD RELEASED" : "🔓 UNLOCKED AT DESTINATION";
        impactGeofencePill.className = "hud-pill pill-green";

        if (!wasInside) {
            logMissionEvent("GEOFENCE", `Entered ${DELIVERY_GEOFENCE_RADIUS_M}m destination geofence (${distMeters}m). Payload box ready for OTP.`);
        }
    } else {
        geofenceLockBadge.textContent = "LOCKED";
        geofenceLockBadge.className = "mini-badge badge-amber";
        geofenceStatusBox.classList.remove('unlocked');
        geofenceIcon.textContent = "🔒";
        geofenceStatusText.textContent = "Locked Outside Geofence";
        geofenceDistanceText.textContent = `${distMeters}m to geofence (${DELIVERY_GEOFENCE_RADIUS_M}m unlock radius)`;
        btnVerifyOtp.disabled = true;
        btnAutofillOtp.classList.add('hidden');

        impactGeofencePill.textContent = "🔒 LOCKED OUTSIDE GEOFENCE";
        impactGeofencePill.className = "hud-pill pill-amber";
    }

    updateDeliveryGeofenceCircle();
}

function handleOtpVerification(sourceInputEl, feedbackEl) {
    if (!state.insideDeliveryGeofence) {
        const msg = "⛔ Tamper Lock: Cannot release outside destination geofence.";
        feedbackEl.textContent = msg;
        feedbackEl.style.color = 'var(--acc-red)';
        otpFeedback.textContent = msg;
        otpFeedback.style.color = 'var(--acc-red)';
        speak("Release blocked. Drone is outside destination geofence.");
        return;
    }

    const entered = (sourceInputEl.value || '').trim();
    otpInput.value = entered;
    otpModalInput.value = entered;

    if (entered !== state.deliveryOtp) {
        const msg = "❌ Invalid 4-Digit OTP. Tamper-proof lock remains active.";
        feedbackEl.textContent = msg;
        feedbackEl.style.color = 'var(--acc-red)';
        otpFeedback.textContent = msg;
        otpFeedback.style.color = 'var(--acc-red)';
        otpModalFeedback.textContent = msg;
        otpModalFeedback.style.color = 'var(--acc-red)';
        logMissionEvent("SECURITY", `Failed OTP attempt (${entered || 'EMPTY'})`);
        speak("Invalid OTP. Payload remains locked.");
        return;
    }

    // Success!
    state.otpVerified = true;
    state.awaitingOtpRelease = false;
    const okMsg = "✅ OTP Verified! Tamper-proof medical box released.";
    otpFeedback.textContent = okMsg;
    otpFeedback.style.color = 'var(--acc-green)';
    otpModalFeedback.textContent = okMsg;
    otpModalFeedback.style.color = 'var(--acc-green)';
    btnVerifyOtp.disabled = true;
    btnAutofillOtp.classList.add('hidden');
    otpArrivalModal.classList.add('hidden');

    updateGeofenceStatus();
    logMissionEvent("SECURITY", `Receiver OTP (${state.deliveryOtp}) verified. Payload released.`);
    completeMissionDelivery();
}

btnToggleOtpView.addEventListener('click', () => {
    state.otpRevealed = !state.otpRevealed;
    renderOtpDisplay();
});

btnGenOtp.addEventListener('click', () => {
    generateNewOtp();
    otpFeedback.textContent = `New Receiver OTP generated (${state.otpRevealed ? state.deliveryOtp : '••••'}).`;
    otpFeedback.style.color = '#93c5fd';
});

btnAutofillOtp.addEventListener('click', () => {
    otpInput.value = state.deliveryOtp;
    otpModalInput.value = state.deliveryOtp;
});

btnModalAutofill.addEventListener('click', () => {
    otpInput.value = state.deliveryOtp;
    otpModalInput.value = state.deliveryOtp;
});

btnVerifyOtp.addEventListener('click', () => handleOtpVerification(otpInput, otpFeedback));
btnModalVerifyOtp.addEventListener('click', () => handleOtpVerification(otpModalInput, otpModalFeedback));

otpInput.addEventListener('input', () => {
    otpInput.value = otpInput.value.replace(/\D/g, '').slice(0, 4);
    otpModalInput.value = otpInput.value;
});
otpModalInput.addEventListener('input', () => {
    otpModalInput.value = otpModalInput.value.replace(/\D/g, '').slice(0, 4);
    otpInput.value = otpModalInput.value;
});

// --- FEATURE 4: 3-WAY DELIVERY MODE & LIVE IMPACT METRICS ---
function setDeliveryMode(mode) {
    state.deliveryMode = mode;
    deliveryModePadBtn.classList.toggle('active', mode === 'PAD');
    deliveryModeWinchBtn.classList.toggle('active', mode === 'WINCH');
    deliveryModeTetherBtn.classList.toggle('active', mode === 'TETHER');

    tetherTelemetryBox.classList.toggle('hidden', mode !== 'TETHER');

    if (mode === 'TETHER') {
        impactDeliveryPill.textContent = "🎯 PATIENT HOME TETHER DROP";
        impactDeliveryPill.className = "hud-pill pill-blue";
        tetherPrecisionVal.textContent = "±1.6m (2.0m Safe Zone)";
        tetherLineVal.textContent = state.insideDeliveryGeofence ? "Hover 18m • Lowering Tether" : "Hover 18m • Line Armed";
        logMissionEvent("DELIVERY_MODE", "Switched to Patient Home Tether Drop (2m Precision, No Landing)");
    } else if (mode === 'WINCH') {
        impactDeliveryPill.textContent = "🪝 WINCH DROP (NO LANDING)";
        impactDeliveryPill.className = "hud-pill pill-blue";
        logMissionEvent("DELIVERY_MODE", "Switched to Winch Drop (No Landing)");
    } else {
        impactDeliveryPill.textContent = "🛬 HOSPITAL HUB LANDING";
        impactDeliveryPill.className = "hud-pill pill-blue";
        logMissionEvent("DELIVERY_MODE", "Switched to Hospital Hub Landing");
    }

    updateDeliveryGeofenceCircle();
    updateImpactMetrics();
}

deliveryModePadBtn.addEventListener('click', () => setDeliveryMode('PAD'));
deliveryModeWinchBtn.addEventListener('click', () => setDeliveryMode('WINCH'));
deliveryModeTetherBtn.addEventListener('click', () => setDeliveryMode('TETHER'));

function calculatePlannedRemainingKm() {
    if (!state.finalTargetLatLng) return 0;

    if (state.utmConflictActive && state.utmWaypoint) {
        return distanceKm(state.droneLatLng, state.utmWaypoint) + distanceKm(state.utmWaypoint, state.finalTargetLatLng);
    }

    if (state.relayMode && state.relayHub && state.relayStage !== 'LEG_2' && !state.coldDiverted) {
        const leg1 = distanceKm(state.droneLatLng, [state.relayHub.lat, state.relayHub.lng]);
        const leg2 = distanceKm([state.relayHub.lat, state.relayHub.lng], state.finalTargetLatLng);
        return leg1 + leg2;
    }

    return distanceKm(state.droneLatLng, state.finalTargetLatLng);
}

function updateImpactMetrics() {
    if (!state.finalTargetLatLng) {
        impactRoadEta.innerHTML = `--:-- <small>(Lock Target)</small>`;
        impactDroneEta.innerHTML = `--:-- <small>(Standby)</small>`;
        impactTimeSaved.innerHTML = `--:-- <small>(Awaiting Route)</small>`;
        state.lastTimeSavedStr = '--:--';
        state.lastRoadEtaStr = '--:--';
        state.lastDroneEtaStr = '--:--';
        updateAedUI();
        return;
    }

    const remainAerialKm = Math.max(0.05, calculatePlannedRemainingKm());
    const roadDistKm = remainAerialKm * 1.65;
    const roadSpeedKmh = state.weather === 'STORM' ? 20 : (state.weather === 'WIND' ? 26 : 30);
    // For 112 OHCA emergency dispatch, include realistic urban ambulance mobilization & signal delay
    const baseRoadDelaySec = state.aedMode ? 540 : 90;
    const roadEtaSec = Math.round((roadDistKm / roadSpeedKmh) * 3600) + baseRoadDelaySec;

    const droneSpeedKmh = getCurrentDroneSpeed();
    const relayOverheadSec = (state.relayMode && state.relayStage !== 'LEG_2' && !state.coldDiverted) ? 12 : 0;
    const deliveryOverheadSec = state.deliveryMode === 'PAD' ? 15 : 5;
    const droneEtaSec = Math.max(5, Math.round((remainAerialKm / droneSpeedKmh) * 3600) + relayOverheadSec + deliveryOverheadSec);

    const savedSec = Math.max(0, roadEtaSec - droneEtaSec);
    const pctSaved = roadEtaSec > 0 ? Math.round((savedSec / roadEtaSec) * 100) : 0;
    // Clinical OHCA heuristic: ~6.5% survival preserved per minute saved before defibrillation
    const savedMins = savedSec / 60;
    const survivalBoostPct = Math.min(72, Math.max(18, Math.round(savedMins * 6.2)));

    const roadStr = formatDuration(roadEtaSec);
    const droneStr = formatDuration(droneEtaSec);
    const savedStr = formatDuration(savedSec);

    state.lastRoadEtaStr = roadStr;
    state.lastDroneEtaStr = droneStr;
    state.lastTimeSavedStr = `${savedStr} (${pctSaved}%)`;
    state.lastRoadEtaMins = Math.max(1, Math.round(roadEtaSec / 60));
    state.lastDroneEtaMins = Math.max(1, Math.round(droneEtaSec / 60));
    state.lastSurvivalBoostPct = survivalBoostPct;

    impactRoadEta.innerHTML = `${roadStr} <small>(${roadDistKm.toFixed(1)} km road)</small>`;
    impactDroneEta.innerHTML = `${droneStr} <small>(${remainAerialKm.toFixed(1)} km air)</small>`;
    impactTimeSaved.innerHTML = `${savedStr} FASTER <small>(${pctSaved}% saved)</small>`;

    updateAedUI();
}

// --- GLOBAL CAP 1: 112 EMERGENCY BYSTANDER MODE (OHCA AED - SWEDEN EVERDRONE) ---
function updateAedUI() {
    if (state.aedMode) {
        aedModeBadge.textContent = "112 OHCA ARMED";
        aedModeBadge.className = "mini-badge badge-red";
        btnAedSosPin.classList.add('armed');
        btnAedSosPin.textContent = "🫀 112 Patient GPS Active (Click Map to Move)";
        aedComparisonCard.classList.remove('hidden');

        if (state.finalTargetLatLng) {
            const roadMins = state.lastRoadEtaMins || 18;
            const droneMins = state.lastDroneEtaMins || 4;
            const boost = state.lastSurvivalBoostPct || 55;
            aedRoadEtaEl.textContent = `${roadMins} mins`;
            aedDroneEtaEl.textContent = `${droneMins} mins`;
            aedTimeSavedEl.textContent = `+${boost}%`;
            aedSurvivalTag.textContent = state.playing ? "112 LIVE DISPATCH" : "SURVIVAL BOOST";
            if (aedBystanderStatus && !state.otpVerified) {
                aedBystanderStatus.textContent = state.playing
                    ? `📞 112 OHCA Linked • Drone bypassing hospitals straight to patient (${state.lastDroneEtaStr})`
                    : `📞 112 OHCA Linked • Bystander alerted — ${roadMins - droneMins} mins faster than Road Ambulance`;
                aedBystanderStatus.style.color = '#fde68a';
            }
        } else {
            aedRoadEtaEl.textContent = "18 mins";
            aedDroneEtaEl.textContent = "4 mins";
            aedTimeSavedEl.textContent = "+58%";
        }
    } else {
        aedModeBadge.textContent = "STANDBY";
        aedModeBadge.className = "mini-badge badge-muted";
        btnAedSosPin.classList.remove('armed');
        btnAedSosPin.textContent = "📞 Trigger 112 OHCA Call & Drop Patient GPS";
        aedComparisonCard.classList.add('hidden');
    }
}

function armAedPatientDispatch() {
    state.aedMode = true;
    state.currentCargo = MEDICAL_CARGOS[0]; // Emergency AED (Cardiac Arrest)
    updateCargoUI();

    // Recommend Patient Home Tether Drop for bystander AED delivery if still on Hub Landing
    if (state.deliveryMode === 'PAD') {
        setDeliveryMode('TETHER');
    }

    // Place a live 112 Patient OHCA GPS pin ~1.8 km across the city (direct patient GPS, bypassing hospitals)
    const angle = Math.random() * Math.PI * 2;
    const offsetDeg = 0.0162; // ~1.8 km aerial -> ~3.0 km road (~15-18 min ambulance vs ~2-4 min AED drone)
    const plat = state.droneLatLng[0] + Math.sin(angle) * offsetDeg;
    const plng = state.droneLatLng[1] + Math.cos(angle) * offsetDeg;

    setTargetPoint(plat, plng, `112 OHCA Patient GPS (${plat.toFixed(4)}, ${plng.toFixed(4)})`, { isPatientPin: true });
    logMissionEvent("112_OHCA_AED", `112 Bystander AED armed for Patient GPS (${plat.toFixed(4)}, ${plng.toFixed(4)})`);
    speak("112 emergency bystander mode active. Emergency AED routing straight to patient GPS location.");
}

btnAedSosPin.addEventListener('click', armAedPatientDispatch);

// --- SMART ADDRESS & NATURAL-LANGUAGE INTENT ENGINE (CARDIO / EMERGENCY LANDING) ---
function parseSmartCommand(rawText, forcedIntent = null) {
    const text = (rawText || '').trim();
    const lower = text.toLowerCase();

    const cardioRegex = /\b(cardio|cardiac|heart|aed|arrest|ohca|112|patient|chest|attack|dil|bystander)\b/i;
    const landingRegex = /\b(emergency landing|landing|land|utaro|utarna|pad|divert|hospital|clinic|safe zone)\b/i;

    let intent = forcedIntent;
    if (!intent) {
        if (cardioRegex.test(lower)) intent = 'CARDIO';
        else if (landingRegex.test(lower)) intent = 'LANDING';
        else intent = state.aedMode ? 'CARDIO' : 'LANDING';
    }

    const wantsNearest = /\b(nearest|closest|paas|pass|najdeek|nazdeek)\b/i.test(lower);

    // Strip English & Hinglish command/preposition noise to isolate the clean address or hospital name
    let cleanPlace = text
        .replace(/\b(emergency landing|safe landing|forced landing|cardiac arrest|heart attack|send aed|dispatch aed|112 call|emergency|cardio|cardiac|heart|aed|ohca|112|bystander|patient|landing|land|divert|utaro|utarna|bhejo|karo|kr do|karna|please|location|address|nearest|closest|najdeek|nazdeek|ke paas|ke pass|par|pe|mein|me|near|at|to|in|for|on)\b/gi, ' ')
        .replace(/\s+/g, ' ')
        .replace(/^[,.\-\s]+|[,.\-\s]+$/g, '')
        .trim();

    if (!cleanPlace) cleanPlace = text;

    return { intent, wantsNearest, cleanPlace, rawText: text };
}

function showSmartFeedback(msg, isError = false) {
    if (!smartIntentFeedback) return;
    smartIntentFeedback.textContent = msg;
    smartIntentFeedback.classList.remove('hidden');
    smartIntentFeedback.style.borderColor = isError ? 'rgba(239,68,68,0.5)' : 'rgba(59,130,246,0.45)';
    smartIntentFeedback.style.background = isError ? 'rgba(239,68,68,0.14)' : 'rgba(59,130,246,0.12)';
    smartIntentFeedback.style.color = isError ? '#fca5a5' : '#bfdbfe';
}

async function resolveIndianLocation(cleanPlace, wantsNearest, intent) {
    const raw = (cleanPlace || '').trim();

    // 1. Direct "nearest" request -> pick closest hospital/hub
    if (wantsNearest && state.hospitals.length > 0 && raw.length < 18) {
        const sorted = [...state.hospitals].sort((a, b) =>
            distanceKm(state.droneLatLng, [a.lat, a.lng]) - distanceKm(state.droneLatLng, [b.lat, b.lng])
        );
        const h = sorted[0];
        return { lat: h.lat, lng: h.lng, label: h.name, fullAddress: h.address || state.currentSectorLabel, isHospital: true };
    }

    // 2. Direct GPS coordinates ("26.9124, 75.7873")
    const gpsMatch = raw.match(/^\s*(-?\d+(?:\.\d+)?)\s*,\s*(-?\d+(?:\.\d+)?)\s*$/);
    if (gpsMatch) {
        const lat = parseFloat(gpsMatch[1]);
        const lng = parseFloat(gpsMatch[2]);
        return { lat, lng, label: `GPS (${lat.toFixed(4)}, ${lng.toFixed(4)})`, fullAddress: `${lat.toFixed(4)}, ${lng.toFixed(4)}`, isHospital: false };
    }

    // 3. Match against loaded hospitals/clinics in current Indian sector
    const qLower = raw.toLowerCase();
    if (qLower.length >= 3 && state.hospitals.length > 0) {
        const matchHosp = state.hospitals.find(h =>
            (h.name || '').toLowerCase().includes(qLower) ||
            (h.address || '').toLowerCase().includes(qLower)
        );
        if (matchHosp) {
            return {
                lat: matchHosp.lat,
                lng: matchHosp.lng,
                label: matchHosp.name,
                fullAddress: matchHosp.address || matchHosp.name,
                isHospital: true
            };
        }
    }

    // 4. Pan-India Nominatim geocoding (try city-scoped first, then All-India)
    const cityHint = (citySearchInput && citySearchInput.value) ? citySearchInput.value.trim() : '';
    const searchCandidates = cityHint && !qLower.includes(cityHint.toLowerCase())
        ? [`${raw}, ${cityHint}, India`, `${raw}, India`]
        : [`${raw}, India`];

    for (const queryStr of searchCandidates) {
        try {
            const url = `https://nominatim.openstreetmap.org/search?format=json&q=${encodeURIComponent(queryStr)}&limit=1&addressdetails=1`;
            const res = await fetch(url);
            if (!res.ok) continue;
            const data = await res.json();
            if (Array.isArray(data) && data.length > 0) {
                const item = data[0];
                const lat = parseFloat(item.lat);
                const lng = parseFloat(item.lon);
                const fullAddress = formatNominatimAddress(item, state.currentSectorLabel) || item.display_name;
                const label = (item.name || raw || 'Target Location').trim();
                const isHospital = (item.type === 'hospital' || item.type === 'clinic' || intent === 'LANDING');
                return { lat, lng, label, fullAddress, isHospital };
            }
        } catch (e) { /* try next candidate */ }
    }

    return null;
}

async function handleSmartLocationCommand(forcedIntent = null) {
    const raw = (smartLocationInput ? smartLocationInput.value : '').trim();
    if (!raw) {
        if (forcedIntent === 'CARDIO') {
            armAedPatientDispatch();
            showSmartFeedback("🧠 Understood: Quick 112 Cardio AED Pin placed near sector.");
            return;
        }
        if (forcedIntent === 'LANDING') {
            if (state.playing) {
                emergencyLanding();
                showSmartFeedback("🧠 Understood: Immediate Emergency Landing initiated.");
            } else if (state.hospitals.length > 0) {
                const nearest = [...state.hospitals].sort((a, b) =>
                    distanceKm(state.droneLatLng, [a.lat, a.lng]) - distanceKm(state.droneLatLng, [b.lat, b.lng])
                )[0];
                setTargetPoint(nearest.lat, nearest.lng, nearest.name, { isHospital: true });
                showSmartFeedback(`🧠 Understood: Nearest Safe Landing Hub ➔ ${nearest.name}`);
            } else {
                showSmartFeedback("Type an address or hospital name first (e.g. 'MI Road Jaipur').", true);
            }
            return;
        }
        showSmartFeedback("Please enter an address or command (e.g. 'cardio at Vaishali Nagar').", true);
        return;
    }

    const parsed = parseSmartCommand(raw, forcedIntent);
    showSmartFeedback(`🔍 Understanding "${parsed.cleanPlace}" as ${parsed.intent === 'CARDIO' ? '112 Cardiac AED' : 'Emergency Landing'}...`);

    const resolved = await resolveIndianLocation(parsed.cleanPlace, parsed.wantsNearest, parsed.intent);
    if (!resolved) {
        showSmartFeedback(`Could not find "${parsed.cleanPlace}" in India map database. Try adding city name.`, true);
        return;
    }

    if (parsed.intent === 'CARDIO') {
        state.aedMode = true;
        state.currentCargo = MEDICAL_CARGOS[0];
        updateCargoUI();
        if (state.deliveryMode === 'PAD') {
            setDeliveryMode('TETHER');
        }

        if (state.playing) {
            state.patientSosPin = [resolved.lat, resolved.lng];
            state.finalTargetLatLng = [resolved.lat, resolved.lng];
            state.targetLatLng = [resolved.lat, resolved.lng];
            state.otpVerified = false;
            state.awaitingOtpRelease = false;
            inputLat.value = resolved.lat.toFixed(5);
            inputLng.value = resolved.lng.toFixed(5);
            configureRoutePaths();
            updateAedUI();
            updateGeofenceStatus();
            updateImpactMetrics();
            renderMapObjects();
        } else {
            setTargetPoint(resolved.lat, resolved.lng, `112 Cardio: ${resolved.label}`, { isPatientPin: true });
        }

        if (map) map.flyTo([resolved.lat, resolved.lng], 15, { duration: 1.4 });
        showSmartFeedback(`🧠 Understood: 112 Cardiac AED Pin ➔ ${resolved.fullAddress}`);
        logMissionEvent("SMART_INTENT", `Cardio AED location resolved: ${resolved.fullAddress}`);
        speak("Cardio emergency address locked. 112 AED route updated.");
    } else {
        state.aedMode = false;
        state.patientSosPin = null;
        if (state.deliveryMode !== 'PAD') {
            setDeliveryMode('PAD');
        }

        if (state.playing) {
            state.finalTargetLatLng = [resolved.lat, resolved.lng];
            state.targetLatLng = [resolved.lat, resolved.lng];
            state.coldDiverted = false;
            state.otpVerified = false;
            state.awaitingOtpRelease = false;
            inputLat.value = resolved.lat.toFixed(5);
            inputLng.value = resolved.lng.toFixed(5);
            configureRoutePaths();
            updateAedUI();
            updateGeofenceStatus();
            updateImpactMetrics();
            renderMapObjects();
            statusBadge.textContent = "DIVERTED: EMERGENCY LANDING";
            statusBadge.classList.remove("hidden");
            setLog(`EMERGENCY LANDING DIVERT: Rerouting active drone to ${resolved.label}`, "yellow");
        } else {
            setTargetPoint(resolved.lat, resolved.lng, resolved.label, { isHospital: resolved.isHospital });
        }

        if (map) map.flyTo([resolved.lat, resolved.lng], 15, { duration: 1.4 });
        showSmartFeedback(`🧠 Understood: Emergency Landing Zone ➔ ${resolved.fullAddress}`);
        logMissionEvent("SMART_INTENT", `Emergency landing address resolved: ${resolved.fullAddress}`);
        speak("Emergency landing address understood and locked.");
    }
}

if (btnSmartResolve) btnSmartResolve.addEventListener('click', () => handleSmartLocationCommand(null));
if (btnAddrCardio) btnAddrCardio.addEventListener('click', () => handleSmartLocationCommand('CARDIO'));
if (btnAddrLanding) btnAddrLanding.addEventListener('click', () => handleSmartLocationCommand('LANDING'));
if (smartLocationInput) {
    smartLocationInput.addEventListener('keydown', (e) => {
        if (e.key === 'Enter') handleSmartLocationCommand(null);
    });
}

// --- GLOBAL CAP 2: MULTI-HOSPITAL METRO "AIR-BRIDGE" NETWORK (SWITZERLAND MATTERNET) ---
function clearAirBridgeLayers() {
    if (state.airBridgeInterval) {
        clearInterval(state.airBridgeInterval);
        state.airBridgeInterval = null;
    }
    airBridgeLines.forEach(l => map && map.removeLayer(l));
    airBridgeNodeMarkers.forEach(m => map && map.removeLayer(m));
    airBridgeShuttleMarkers.forEach(m => map && map.removeLayer(m));
    airBridgeLines = [];
    airBridgeNodeMarkers = [];
    airBridgeShuttleMarkers = [];
}

function buildAirBridgeNodes() {
    const center = state.droneLatLng;
    const roles = [
        { role: "Central Hospital Hub", badge: "🏥", sample: "O+ Blood Units" },
        { role: "Regional Blood Bank", badge: "🩸", sample: "Packed RBC Units" },
        { role: "Metro Pathology Lab", badge: "🔬", sample: "Stat Biopsy #B-14" },
        { role: "Trauma & Cardiac Center", badge: "🏥", sample: "Plasma Batch #9" },
        { role: "Diagnostic Reference Lab", badge: "🔬", sample: "Cross-Match Sample" }
    ];

    const nodes = [];
    const pool = [...state.hospitals];
    for (let i = 0; i < 5; i++) {
        const meta = roles[i];
        if (pool[i]) {
            nodes.push({
                lat: pool[i].lat,
                lng: pool[i].lng,
                name: pool[i].name,
                role: meta.role,
                badge: meta.badge,
                sample: meta.sample
            });
        } else {
            const a = (i / 5) * Math.PI * 2;
            const r = 0.009;
            nodes.push({
                lat: center[0] + Math.sin(a) * r,
                lng: center[1] + Math.cos(a) * r,
                name: meta.role,
                role: meta.role,
                badge: meta.badge,
                sample: meta.sample
            });
        }
    }
    return nodes;
}

function startAirBridgeNetwork() {
    clearAirBridgeLayers();
    state.airBridgeActive = true;
    state.airBridgeDeliveries = 0;
    state.airBridgeNodes = buildAirBridgeNodes();
    airbridgeStatusPanel.classList.remove('hidden');
    airbridgeNodesCount.textContent = `${state.airBridgeNodes.length} Hubs Connected`;
    airbridgeLoopsCount.textContent = `0 Deliveries`;

    const nodes = state.airBridgeNodes;
    // Draw connected loop + cross-link mesh between the 5 hubs
    const loopPts = [...nodes.map(n => [n.lat, n.lng]), [nodes[0].lat, nodes[0].lng]];
    airBridgeLines.push(
        L.polyline(loopPts, { color: '#10b981', weight: 2.5, opacity: 0.75, dashArray: '6, 6' }).addTo(map)
    );
    if (nodes.length >= 4) {
        airBridgeLines.push(
            L.polyline([[nodes[0].lat, nodes[0].lng], [nodes[2].lat, nodes[2].lng]], { color: '#34d399', weight: 1.8, opacity: 0.55, dashArray: '4, 6' }).addTo(map),
            L.polyline([[nodes[1].lat, nodes[1].lng], [nodes[3].lat, nodes[3].lng]], { color: '#34d399', weight: 1.8, opacity: 0.55, dashArray: '4, 6' }).addTo(map)
        );
    }

    nodes.forEach(n => {
        const icon = L.divIcon({
            className: 'airbridge-node-icon',
            html: `<div style="background:#064e3b;border:2px solid #34d399;color:#fff;width:26px;height:26px;border-radius:50%;display:flex;align-items:center;justify-content:center;font-size:13px;box-shadow:0 0 12px rgba(16,185,129,0.7);">${n.badge}</div>`,
            iconSize: [26, 26],
            iconAnchor: [13, 13]
        });
        const m = L.marker([n.lat, n.lng], { icon, zIndexOffset: 1200 })
            .addTo(map)
            .bindTooltip(`${n.badge} ${escapeHtml(n.role)}: ${escapeHtml(n.name)}`, {
                direction: 'top', className: 'airbridge-tooltip', offset: [0, -12]
            });
        airBridgeNodeMarkers.push(m);
    });

    // Spawn 2 continuous automated shuttles
    state.airBridgeShuttles = [
        { id: 'AB-1', fromIdx: 1, toIdx: 0, progress: 0.0, cargo: '🩸 O+ Blood Units' },
        { id: 'AB-2', fromIdx: 2, toIdx: 3, progress: 0.35, cargo: '🔬 Biopsy #B-14' }
    ];

    state.airBridgeShuttles.forEach(sh => {
        const from = nodes[sh.fromIdx];
        const m = L.marker([from.lat, from.lng], { icon: ghostDroneIcon, zIndexOffset: 1600 })
            .addTo(map)
            .bindTooltip(`${sh.id}: ${sh.cargo}`, { permanent: true, direction: 'right', className: 'airbridge-tooltip', offset: [10, 0] });
        airBridgeShuttleMarkers.push(m);
    });

    state.airBridgeInterval = setInterval(() => {
        if (!state.airBridgeActive || state.airBridgeNodes.length < 2) return;
        state.airBridgeShuttles.forEach((sh, i) => {
            sh.progress += 0.08;
            if (sh.progress >= 1.0) {
                sh.progress = 0;
                sh.fromIdx = sh.toIdx;
                sh.toIdx = (sh.toIdx + 1) % state.airBridgeNodes.length;
                state.airBridgeDeliveries++;
                airbridgeLoopsCount.textContent = `${state.airBridgeDeliveries} Deliveries`;
            }
            const a = state.airBridgeNodes[sh.fromIdx];
            const b = state.airBridgeNodes[sh.toIdx];
            const curLat = a.lat + (b.lat - a.lat) * sh.progress;
            const curLng = a.lng + (b.lng - a.lng) * sh.progress;
            const marker = airBridgeShuttleMarkers[i];
            if (marker) {
                marker.setLatLng([curLat, curLng]);
                marker.setTooltipContent(`${sh.id}: ${sh.cargo} ➔ ${b.badge}`);
            }
        });
    }, 650);

    logMissionEvent("AIR_BRIDGE", `Metro Air-Bridge Network activated across ${nodes.length} hubs (Blood Banks, Labs, Hospitals)`);
    setLog("Metro Air-Bridge Network LIVE: Automated blood & biopsy shuttles running.", "green");
    speak("Metro air bridge network activated.");
}

function stopAirBridgeNetwork() {
    state.airBridgeActive = false;
    clearAirBridgeLayers();
    airbridgeStatusPanel.classList.add('hidden');
}

toggleAirBridge.addEventListener('change', () => {
    if (toggleAirBridge.checked) {
        startAirBridgeNetwork();
    } else {
        stopAirBridgeNetwork();
        setLog("Metro Air-Bridge Network paused.", "yellow");
    }
});

// --- GLOBAL CAP 4: AUTOMATED UTM AIRSPACE DECONFLICTION (U-SPACE / FAA UTM) ---
function updateUtmUI() {
    if (state.utmConflictActive) {
        utmAltitudeBadge.className = "metric-badge-v utm-badge-divert";
        utmAltitudeBadge.innerHTML = `🛫 Alt: <b>${state.utmAltitude}m</b> | <b>${state.utmCorridor}</b>`;
        btnUtmClear.classList.remove('hidden');
    } else {
        utmAltitudeBadge.className = "metric-badge-v utm-badge-clear";
        utmAltitudeBadge.innerHTML = `🛫 Alt: <b>${state.utmAltitude}m</b> | <b>${state.utmCorridor}</b>`;
        btnUtmClear.classList.add('hidden');
    }
}

function clearUtmConflictLayers() {
    if (utmConflictCircle && map) { map.removeLayer(utmConflictCircle); utmConflictCircle = null; }
    if (utmAirAmbMarker && map) { map.removeLayer(utmAirAmbMarker); utmAirAmbMarker = null; }
    if (utmCorridorPolyline) utmCorridorPolyline.setLatLngs([]);
}

function triggerUtmConflict() {
    clearUtmConflictLayers();
    const target = state.finalTargetLatLng || [state.droneLatLng[0] + 0.006, state.droneLatLng[1] + 0.006];
    if (!state.finalTargetLatLng) {
        setTargetPoint(target[0], target[1], "UTM Test Sector");
    }

    const dlat = target[0] - state.droneLatLng[0];
    const dlng = target[1] - state.droneLatLng[1];
    const len = Math.sqrt(dlat * dlat + dlng * dlng) || 0.005;

    // Conflict center midway along active corridor
    const cLat = state.droneLatLng[0] + dlat * 0.45;
    const cLng = state.droneLatLng[1] + dlng * 0.45;
    state.utmConflictCenter = [cLat, cLng];

    // Perpendicular lateral shift for Corridor-B avoidance waypoint
    const perpLat = (-dlng / len) * 0.0032;
    const perpLng = (dlat / len) * 0.0032;
    state.utmWaypoint = [cLat + perpLat, cLng + perpLng];

    state.utmConflictActive = true;
    state.utmAltitude = 60;
    state.utmCorridor = 'CORRIDOR-B (SHIFTED)';

    // Spawn restricted UTM zone + incoming Air-Ambulance
    utmConflictCircle = L.circle(state.utmConflictCenter, {
        radius: 220,
        color: '#f59e0b',
        fillColor: '#ef4444',
        fillOpacity: 0.24,
        weight: 2,
        dashArray: '6, 4'
    }).addTo(map);

    state.utmAirAmbPos = [cLat - perpLat * 0.9, cLng - perpLng * 0.9];
    state.utmAirAmbVector = [perpLat * 0.06, perpLng * 0.06];
    const ambIcon = L.divIcon({
        className: 'utm-amb-icon',
        html: `<div style="background:#b45309;border:2px solid #fde68a;color:#fff;padding:3px 7px;border-radius:12px;font-size:11px;font-weight:800;white-space:nowrap;box-shadow:0 0 12px #f59e0b;">🚁 AIR-AMBULANCE (120m)</div>`,
        iconSize: [145, 24],
        iconAnchor: [72, 12]
    });
    utmAirAmbMarker = L.marker(state.utmAirAmbPos, { icon: ambIcon, zIndexOffset: 1850 }).addTo(map);

    utmAlertTitle.textContent = "UTM AIRSPACE DECONFLICTION ACTIVE";
    utmAlertDesc.textContent = "Incoming Air-Ambulance (120m) detected! Auto-dropping altitude 120m ➔ 60m & shifting to Corridor-B.";
    utmAlertBanner.classList.remove('hidden');

    configureRoutePaths();
    updateUtmUI();
    updateImpactMetrics();

    setLog("UTM ALERT: Air-Ambulance conflict! Altitude 120m ➔ 60m, shifted to CORRIDOR-B.", "yellow");
    logMissionEvent("UTM", "Airspace conflict detected. Dropped altitude 120m -> 60m and shifted to CORRIDOR-B");
    speak("Airspace conflict detected. Dropping altitude to 60 meters and shifting air corridor.");
}

function clearUtmConflict(autoCleared = false) {
    state.utmConflictActive = false;
    state.utmWaypoint = null;
    state.utmConflictCenter = null;
    state.utmAltitude = 120;
    state.utmCorridor = 'CORRIDOR-A';
    utmAlertBanner.classList.add('hidden');
    clearUtmConflictLayers();
    configureRoutePaths();
    updateUtmUI();
    updateImpactMetrics();
    const msg = autoCleared
        ? "UTM Corridor Clear: Resuming 120m altitude on CORRIDOR-A."
        : "UTM Airspace Cleared: Restored 120m CORRIDOR-A.";
    setLog(msg, "green");
    logMissionEvent("UTM", msg);
}

btnUtmConflict.addEventListener('click', triggerUtmConflict);
btnUtmClear.addEventListener('click', () => clearUtmConflict(false));

// --- TELEMETRY & MAP RENDERING ---
function updateTelemetryUI() {
    if (state.battery < 0) state.battery = 0;
    const displayPct = Math.min(100, (state.battery / 500) * 100);
    batteryVal.textContent = displayPct.toFixed(0) + "%";
    batteryBar.style.height = displayPct + "%";

    if (state.playing && state.targetLatLng) {
        let speed = getCurrentDroneSpeed();
        speed += Math.floor(Math.random() * 3) - 1;

        const remainKm = calculatePlannedRemainingKm();
        const etaSeconds = Math.ceil((remainKm / speed) * 3600);
        const etaStr = formatDuration(etaSeconds);

        speedBadge.innerHTML = `🚀 <b style="color:#10b981">${speed} km/h</b> | ETA: <b>${etaStr}</b>`;
    } else if (state.playing) {
        const speed = getCurrentDroneSpeed();
        speedBadge.innerHTML = `🚀 Speed: <b style="color:#10b981">${speed} km/h</b>`;
    }

    if (displayPct < 30) {
        batteryBar.classList.add('battery-low-pulse');
        batteryVal.classList.add('text-warning');
        signalBadge.classList.remove('hidden');
        signalBadge.textContent = "SIGNAL: LOW POWER";
        if (state.playing && Math.round(displayPct) === 29) {
            speak("Warning. Battery low. Recommend immediate landing.");
        }
    } else {
        batteryBar.classList.remove('battery-low-pulse');
        batteryVal.classList.remove('text-warning');
        signalBadge.classList.add('hidden');
        batteryBar.style.backgroundColor = 'var(--acc-green)';
    }

    if (displayPct < 10 && state.playing) {
        signalLostOverlay.classList.remove('hidden');
        signalBadge.textContent = "COMM LINK UNSTABLE";
        if (criticalAlert.classList.contains('hidden')) {
            criticalAlert.classList.remove('hidden');
            speak("Critical Battery. Communication link degraded. Brace for emergency protocols.");
        }
    } else {
        signalLostOverlay.classList.add('hidden');
        if (displayPct >= 10) criticalAlert.classList.add('hidden');
    }
}

function renderMapObjects() {
    if (droneMarker) map.removeLayer(droneMarker);
    if (relayHubMarker) { map.removeLayer(relayHubMarker); relayHubMarker = null; }
    if (patientSosMarker) { map.removeLayer(patientSosMarker); patientSosMarker = null; }
    hospitalMarkers.forEach(m => map.removeLayer(m));
    obstacleMarkers.forEach(m => map.removeLayer(m));
    geofencePolygons.forEach(p => map.removeLayer(p));
    ghostMarkers.forEach(m => map.removeLayer(m));

    hospitalMarkers = [];
    obstacleMarkers = [];
    geofencePolygons = [];
    ghostMarkers = [];

    // Restricted Airspace Geofences
    state.geofences.forEach(pts => {
        const p = L.polygon(pts, { color: '#ef4444', fillColor: '#ef4444', fillOpacity: 0.15, weight: 2, dashArray: '4, 4' }).addTo(map);
        geofencePolygons.push(p);
    });

    // Hospitals & Cold-Storage Clinics (Big + Small)
    let permanentShown = 0;
    state.hospitals.forEach(h => {
        const coldLabel = h.isColdStorage ? `<br><span style="color:#38bdf8;font-weight:700;">❄️ Cold-Storage Hub (2–6°C)</span>` : '';
        const divTag = (state.coldDiverted && state.divertHub && state.divertHub.name === h.name)
            ? `<br><span style="color:#f59e0b;font-weight:800;">⚠️ ACTIVE COLD DIVERSION TARGET</span>` : '';
        const addrLine = h.address || state.currentSectorLabel || 'India';
        const shortAddr = addrLine.length > 52 ? addrLine.slice(0, 49) + '...' : addrLine;
        const prefix = h.isColdStorage ? '❄️ ' : (h.sizeCategory === 'SMALL' ? '🩺 ' : '🏥 ');
        const isSelected = state.finalTargetLatLng &&
            Math.abs(state.finalTargetLatLng[0] - h.lat) < 0.0002 &&
            Math.abs(state.finalTargetLatLng[1] - h.lng) < 0.0002;

        // Show permanent map labels on top 10 major/nearest facilities + selected target; hover works on all
        const showPermanent = isSelected || (permanentShown < 10 && (!h.isUnnamed || state.hospitals.length <= 12));
        if (showPermanent && !isSelected) permanentShown++;

        const specLine = h.specialty ? `<br><span style="color:#93c5fd;">🩺 ${escapeHtml(h.specialty)} • ${escapeHtml(h.emergencyStatus || '24×7')}</span>` : '';
        const ownerLine = h.ownership ? `<br><span style="color:#6ee7b7;">🏛️ ${escapeHtml(h.ownership)}${h.beds ? ' • ' + escapeHtml(h.beds) : ''}</span>` : '';
        const phoneLine = h.phone ? `<br><span style="color:#fde68a;">📞 ${escapeHtml(h.phone)}</span>` : '';

        const m = L.marker([h.lat, h.lng], {
            icon: h.sizeCategory === 'SMALL' ? smallHospitalIcon : hospitalIcon,
            riseOnHover: true
        }).addTo(map)
            .bindPopup(
                `<b>${prefix}${escapeHtml(h.name)}</b><br>` +
                `<span style="color:#cbd5e1;">📍 ${escapeHtml(addrLine)}</span>` +
                `${specLine}${ownerLine}${phoneLine}` +
                `<br><small style="color:#60a5fa;">${escapeHtml(h.facilityLabel || 'Safe Landing Zone')}</small>${coldLabel}${divTag}<br>` +
                `<small style="color:#94a3b8">${h.lat.toFixed(4)}, ${h.lng.toFixed(4)}</small><br>` +
                `<button type="button" onclick="window.openHospitalInGoogleMaps('${escapeHtml(h.name)}','${escapeHtml(addrLine)}',${h.lat},${h.lng})" style="margin-top:5px;background:#10b981;color:#042f2e;border:none;border-radius:4px;padding:3px 8px;font-size:11px;font-weight:800;cursor:pointer;">🗺️ Google Maps Preview</button>`
            )
            .bindTooltip(
                `<span class="hospital-label-name">${prefix}${escapeHtml(h.name)}</span>` +
                `<span class="hospital-label-addr">📍 ${escapeHtml(shortAddr)}</span>`,
                {
                    permanent: showPermanent,
                    direction: 'top',
                    className: h.isColdStorage ? 'hospital-tactical-label cold-hub-tooltip' : 'hospital-tactical-label',
                    offset: [0, h.sizeCategory === 'SMALL' ? -22 : -32],
                    opacity: 1
                }
            );

        m._hospitalRef = h;
        m.on('click', () => {
            if (h.needsReverseAddress) reverseGeocodeSingleHospital(h);
            if (!state.playing && !state.awaitingOtpRelease) {
                setTargetPoint(h.lat, h.lng, h.name, { isHospital: true });
            }
        });

        hospitalMarkers.push(m);
    });

    // Patient Cardiac SOS Pin (Everdrone AED Mode)
    if (state.patientSosPin) {
        const sosIcon = L.divIcon({
            className: 'patient-sos-div-icon',
            html: `<div style="background:#dc2626;border:2px solid #fecaca;color:#fff;width:32px;height:32px;border-radius:50%;display:flex;align-items:center;justify-content:center;font-size:16px;box-shadow:0 0 18px #ef4444;">🫀</div>`,
            iconSize: [32, 32],
            iconAnchor: [16, 16]
        });
        patientSosMarker = L.marker(state.patientSosPin, { icon: sosIcon, zIndexOffset: 1900 })
            .addTo(map)
            .bindTooltip(`🫀 PATIENT CARDIAC SOS PIN (${state.patientSosPin[0].toFixed(4)}, ${state.patientSosPin[1].toFixed(4)})`, {
                permanent: true, direction: 'top', className: 'patient-sos-tooltip', offset: [0, -16]
            });
    }

    // Obstacles
    state.obstacles.forEach(o => {
        const m = L.marker([o.lat, o.lng], { icon: (o.type === 'HOUSE' ? houseIcon : mountainIcon) }).addTo(map);
        obstacleMarkers.push(m);
    });

    // Relay Hub Marker (if Relay-Hop Mode Active)
    if (state.relayMode && state.relayHub && !state.coldDiverted) {
        const relayIcon = L.divIcon({
            className: 'relay-hub-div-icon',
            html: `<div style="background:#5b21b6;border:2px solid #c4b5fd;color:#fff;width:30px;height:30px;border-radius:50%;display:flex;align-items:center;justify-content:center;font-size:15px;box-shadow:0 0 16px #8b5cf6;">🔁</div>`,
            iconSize: [30, 30],
            iconAnchor: [15, 15]
        });
        relayHubMarker = L.marker([state.relayHub.lat, state.relayHub.lng], { icon: relayIcon, zIndexOffset: 1500 })
            .addTo(map)
            .bindTooltip(`🔁 RELAY HUB: ${state.relayHub.name}`, {
                permanent: true, direction: 'bottom', className: 'relay-hub-tooltip', offset: [0, 14]
            });
    }

    // Active Drone Marker
    droneMarker = L.marker(state.droneLatLng, { icon: droneIcon, zIndexOffset: 2000 }).addTo(map);

    // Ghost / Swarm Drones
    if (state.geofences.length > 0) {
        const betaPos = (state.relayMode && state.relayHub && state.relayStage === 'LEG_1')
            ? [state.relayHub.lat, state.relayHub.lng]
            : [state.droneLatLng[0] + 0.005, state.droneLatLng[1] + 0.005];
        const g1 = L.marker(betaPos, { icon: ghostDroneIcon, opacity: 0.7 }).addTo(map);
        const g2 = L.marker([state.droneLatLng[0] - 0.004, state.droneLatLng[1] + 0.008], { icon: ghostDroneIcon, opacity: 0.55 }).addTo(map);
        ghostMarkers.push(g1, g2);
    }

    updateDeliveryGeofenceCircle();
}

function triggerRelayHandoff() {
    state.handoffInProgress = true;
    state.relayStage = 'HANDOFF';
    updateRelayUI();

    relayBannerDesc.textContent = `SR-ALPHA docked at ${state.relayHub.name}. Transferring ${state.currentCargo.name} to SR-BETA...`;
    relayHandoffBanner.classList.remove('hidden');
    setLog(`RELAY HANDOFF: Transferring payload from SR-ALPHA to SR-BETA at ${state.relayHub.name}...`, "yellow");
    logMissionEvent("RELAY-HOP", `SR-ALPHA reached ${state.relayHub.name} (${state.leg1Dist.toFixed(2)} km). Handing off to SR-BETA.`);
    speak("Relay hub reached. Transferring medical payload from SR-Alpha to SR-Beta.");

    state.handoffTimeout = setTimeout(() => {
        if (!state.playing) return;
        state.handoffInProgress = false;
        state.relayStage = 'LEG_2';
        state.currentSerial = "SR-ALPHA ➔ SR-BETA";
        state.battery = 500.0; // Fresh battery on SR-BETA extends effective mission range
        state.targetLatLng = [...state.finalTargetLatLng];

        fpvLabel.textContent = "● REC FPV-BETA";
        relayHandoffBanner.classList.add('hidden');
        relayLeg1Polyline.setLatLngs([]);
        relayLeg2Polyline.setLatLngs([state.droneLatLng, state.finalTargetLatLng]);

        updateRelayUI();
        updateTelemetryUI();
        setLog(`LEG 2 ACTIVE: SR-BETA airborne with fresh battery toward final destination.`, "green");
        logMissionEvent("RELAY-HOP", "SR-BETA departed relay hub for Leg 2.");
        speak("Handoff complete. SR-Beta airborne to final destination.");
    }, RELAY_HANDOFF_MS);
}

function completeMissionDelivery() {
    if (state.coldDiverted && state.divertHub) {
        state.payloadTemp = COLD_TEMP_NOMINAL;
        updateColdChainUI();
        coldchainAlertBanner.classList.add('hidden');
        statusBadge.textContent = "COLD-CHAIN SAVED: SECURED";
        setLog(`COLD-CHAIN SAVED: Payload secured at ${state.divertHub.name} & cooled to 3.8°C!`, "green");
        speak("Cold chain payload secured at cold storage hub.");
    } else if (state.deliveryMode === 'TETHER') {
        tetherPrecisionVal.textContent = "±1.4m (2.0m Safe Zone ✓)";
        tetherLineVal.textContent = "Released at 18m • Ground Landing: NONE";
        statusBadge.textContent = state.aedMode ? "AED DELIVERED: TETHER DROP" : "MISSION SUCCESS: TETHER DROP";
        setLog("PRECISION TETHER DROP COMPLETE: 2m safe zone verified, AED/payload released without ground landing.", "green");
        speak("Precision tether drop complete. Payload released within 2 meter safe zone.");
    } else if (state.deliveryMode === 'WINCH') {
        statusBadge.textContent = "MISSION SUCCESS: WINCH DROP";
        setLog("WINCH DROP COMPLETE: Payload lowered on tether & OTP verified. Drone holding hover.", "green");
        speak("Winch drop complete. Medical box verified and released.");
    } else {
        statusBadge.textContent = state.aedMode ? "AED DELIVERED: HUB LANDED" : "MISSION SUCCESS: PAD LANDED";
        setLog("SAFE PAD LANDING COMPLETE: Payload OTP verified & secured.", "green");
        speak("Safe pad landing successful. Medical payload released.");
    }

    statusBadge.classList.remove("hidden");

    if (state.aedMode && aedBystanderStatus) {
        aedBystanderStatus.textContent = "⚡ AED DELIVERED TO BYSTANDER — ADMINISTER HEART SHOCK NOW!";
        aedBystanderStatus.style.color = '#6ee7b7';
        aedSurvivalTag.textContent = "SHOCK READY ✓";
    }

    if (state.relayMode && !state.coldDiverted) {
        state.relayStage = 'COMPLETE';
        updateRelayUI();
    }

    if (droneMarker && droneMarker.getElement()) {
        if (state.deliveryMode === 'WINCH' || state.deliveryMode === 'TETHER') {
            droneMarker.getElement().classList.add('drone-winch-hover');
        } else {
            droneMarker.setOpacity(0.45);
            droneMarker.getElement().classList.add('drone-landed');
        }
    }

    fpvCamera.classList.add('hidden');
    stopSimulation();
}

function moveDrone(dlat, dlng) {
    if (!state.playing || state.handoffInProgress || state.awaitingOtpRelease) return;

    const nlat = state.droneLatLng[0] + dlat;
    const nlng = state.droneLatLng[1] + dlng;

    // Restricted Airspace Check
    let insideGeofence = false;
    state.geofences.forEach(pts => {
        const lats = pts.map(p => p[0]);
        const lngs = pts.map(p => p[1]);
        if (nlat >= Math.min(...lats) && nlat <= Math.max(...lats) && nlng >= Math.min(...lngs) && nlng <= Math.max(...lngs)) {
            insideGeofence = true;
        }
    });

    if (insideGeofence) {
        if (!state.geofenceWarning) {
            state.geofenceWarning = true;
            speak("Warning. Entering Restricted Airspace.");
            setLog("WARNING: Restricted Airspace Breached!", "red");
            noLandingBadge.classList.remove('hidden');
            noLandingBadge.innerHTML = "<span class='warning-icon'>⛔</span> RESTRICTED AIRSPACE";
        }
    } else {
        state.geofenceWarning = false;
        noLandingBadge.classList.add('hidden');
    }

    state.droneLatLng = [nlat, nlng];
    droneMarker.setLatLng(state.droneLatLng);
    fpvCoord.textContent = `N: ${nlat.toFixed(4)} E: ${nlng.toFixed(4)}`;

    // Update active predicted polylines
    if (state.utmConflictActive && state.utmWaypoint && utmCorridorPolyline) {
        utmCorridorPolyline.setLatLngs([state.droneLatLng, state.utmWaypoint, state.finalTargetLatLng || state.targetLatLng]);
        if (utmAirAmbMarker && state.utmAirAmbPos && state.utmAirAmbVector) {
            state.utmAirAmbPos = [
                state.utmAirAmbPos[0] + state.utmAirAmbVector[0],
                state.utmAirAmbPos[1] + state.utmAirAmbVector[1]
            ];
            utmAirAmbMarker.setLatLng(state.utmAirAmbPos);
        }
    } else if (state.coldDiverted && state.targetLatLng) {
        reroutePolyline.setLatLngs([state.droneLatLng, state.targetLatLng]);
    } else if (state.relayMode && state.relayStage === 'LEG_1' && state.relayHub) {
        relayLeg1Polyline.setLatLngs([state.droneLatLng, [state.relayHub.lat, state.relayHub.lng]]);
    } else if (state.relayMode && state.relayStage === 'LEG_2' && state.finalTargetLatLng) {
        relayLeg2Polyline.setLatLngs([state.droneLatLng, state.finalTargetLatLng]);
    } else if (state.targetLatLng) {
        state.predictedPath = [state.droneLatLng, state.targetLatLng];
        predictedPolyline.setLatLngs(state.predictedPath);
    }

    // Update live Tether precision telemetry while flying
    if (state.deliveryMode === 'TETHER') {
        const jitter = (1.3 + Math.random() * 0.5).toFixed(1);
        tetherPrecisionVal.textContent = `±${jitter}m (2.0m Safe Zone)`;
        tetherLineVal.textContent = state.insideDeliveryGeofence ? "Hover 18m • Lowering Tether" : "Hover 18m • Line Armed";
    }

    const lastPoint = state.flightPath[state.flightPath.length - 1];
    const dist = distanceKm(lastPoint, [nlat, nlng]);
    state.totalDistance += dist;

    if (state.relayMode && !state.coldDiverted) {
        if (state.relayStage === 'LEG_1') state.leg1Dist += dist;
        else if (state.relayStage === 'LEG_2') state.leg2Dist += dist;
        updateRelayUI();
    }

    state.flightPath.push([nlat, nlng]);
    trailPolyline.setLatLngs(state.flightPath);
    map.panTo(state.droneLatLng, { animate: true });

    // Simulate Ghost Drone patrol movement (keep SR-BETA docked at hub during Leg 1)
    if (ghostMarkers.length === 2 && Math.random() > 0.5) {
        const [g1, g2] = ghostMarkers;
        if (!(state.relayMode && state.relayStage === 'LEG_1')) {
            g1.setLatLng([g1.getLatLng().lat + (Math.random() - 0.5) * 0.001, g1.getLatLng().lng + (Math.random() - 0.5) * 0.001]);
        }
        g2.setLatLng([g2.getLatLng().lat + (Math.random() - 0.5) * 0.001, g2.getLatLng().lng + (Math.random() - 0.5) * 0.001]);
    }

    // Live Cold-Chain temperature fluctuation
    if (state.tempSpikeActive) {
        state.payloadTemp = Math.min(9.5, state.payloadTemp + (Math.random() * 0.12));
    } else {
        state.payloadTemp = Math.max(2.6, Math.min(4.8, state.payloadTemp + (Math.random() - 0.5) * 0.16));
    }
    updateColdChainUI();

    // Battery drain
    const distMoved = Math.sqrt(Math.pow(dlat, 2) + Math.pow(dlng, 2)) * 111 * 1000;
    const weatherMultiplier = (state.weather === 'CLEAR') ? 1.0 : (state.weather === 'WIND' ? 2.5 : 4.0);
    let cost = (distMoved / 50) * weatherMultiplier;
    if (cost < 0.1) cost = 0.1;
    state.battery -= cost;

    updateGeofenceStatus();
    updateTelemetryUI();
    updateImpactMetrics();

    if (state.battery <= 0) {
        setLog("UPLINK LOST: Drone Crashed.", "red");
        statusBadge.textContent = "MISSION FAILED";
        statusBadge.classList.remove("hidden");

    if (state.aedMode && aedBystanderStatus) {
        aedBystanderStatus.textContent = "⚡ AED DELIVERED TO BYSTANDER — ADMINISTER HEART SHOCK NOW!";
        aedBystanderStatus.style.color = '#6ee7b7';
        aedSurvivalTag.textContent = "SHOCK READY ✓";
    }
        speak("Mission failed. All signals lost.");
        fpvCamera.classList.add('hidden');
        stopSimulation();
        return;
    }

    // Check UTM avoidance waypoint clearance
    if (state.utmConflictActive && state.utmWaypoint) {
        const distToWp = Math.sqrt(Math.pow(state.utmWaypoint[0] - nlat, 2) + Math.pow(state.utmWaypoint[1] - nlng, 2));
        if (distToWp < 0.001) {
            clearUtmConflict(true);
            return;
        }
    }

    // Check Relay Hub arrival during Leg 1
    if (state.relayMode && state.relayStage === 'LEG_1' && state.relayHub && !state.coldDiverted && !state.utmConflictActive) {
        const distToHub = Math.sqrt(Math.pow(state.relayHub.lat - nlat, 2) + Math.pow(state.relayHub.lng - nlng, 2));
        if (distToHub < 0.001) {
            state.droneLatLng = [state.relayHub.lat, state.relayHub.lng];
            droneMarker.setLatLng(state.droneLatLng);
            triggerRelayHandoff();
            return;
        }
    }

    // Check arrival at final target or hospital (when not in Leg 1 of relay and not in UTM detour)
    const activeFinal = state.finalTargetLatLng || state.targetLatLng;
    let atTargetArea = false;
    if (activeFinal && !state.utmConflictActive) {
        const distToTarget = Math.sqrt(Math.pow(activeFinal[0] - nlat, 2) + Math.pow(activeFinal[1] - nlng, 2));
        if (distToTarget < 0.001) atTargetArea = true;
    }

    const atHospital = (!state.aedMode && !state.patientSosPin && !state.utmConflictActive && (!state.relayMode || state.relayStage === 'LEG_2' || state.coldDiverted))
        ? state.hospitals.find(h => Math.abs(h.lat - nlat) < 0.0012 && Math.abs(h.lng - nlng) < 0.0012 &&
            (!activeFinal || distanceKm([h.lat, h.lng], activeFinal) < 0.25))
        : null;

    if (atTargetArea || atHospital) {
        if (atHospital && !state.coldDiverted) {
            state.droneLatLng = [atHospital.lat, atHospital.lng];
        } else if (activeFinal) {
            state.droneLatLng = [...activeFinal];
        }
        droneMarker.setLatLng(state.droneLatLng);
        updateGeofenceStatus();

        // Require 4-Digit Receiver OTP release upon arrival inside geofence
        if (!state.otpVerified) {
            state.awaitingOtpRelease = true;
            clearInterval(state.interval);
            state.playing = false;
            btnStart.textContent = "🔐 Awaiting OTP";
            btnStart.disabled = true;

            statusBadge.textContent = "AWAITING RECEIVER OTP";
            statusBadge.classList.remove("hidden");

            const arrivalVerb = state.deliveryMode === 'TETHER'
                ? "Drone hovering 18m over 2m safe drop zone (Patient Home Tether Drop)."
                : (state.deliveryMode === 'WINCH'
                    ? "Drone hovering over drop zone (Winch Mode)."
                    : "Drone landed safely on hospital pad.");
            otpModalModeDesc.textContent = `${arrivalVerb} Enter the 4-digit Receiver OTP to release the tamper-proof medical payload box.`;
            otpModalInput.value = '';
            otpModalFeedback.textContent = "Awaiting 4-digit receiver confirmation...";
            otpModalFeedback.style.color = 'var(--text-muted)';
            otpArrivalModal.classList.remove('hidden');

            setLog("ARRIVAL INSIDE GEOFENCE: Enter 4-digit Receiver OTP to release payload.", "green");
            logMissionEvent("ARRIVAL", `${arrivalVerb} Waiting for 4-digit OTP release.`);
            speak("Destination geofence reached. Enter 4 digit receiver OTP to release payload.");
            return;
        }

        completeMissionDelivery();
    }
}

function initMission() {
    clearInterval(state.interval);
    if (state.handoffTimeout) {
        clearTimeout(state.handoffTimeout);
        state.handoffTimeout = null;
    }

    state.playing = false;
    state.handoffInProgress = false;
    state.awaitingOtpRelease = false;
    state.otpVerified = false;
    state.coldDiverted = false;
    state.divertHub = null;
    state.tempSpikeActive = false;
    state.payloadTemp = COLD_TEMP_NOMINAL;
    state.leg1Dist = 0;
    state.leg2Dist = 0;
    state.relayStage = state.relayMode ? 'LEG_1' : 'DIRECT';
    state.missionEvents = [];
    state.utmConflictActive = false;
    state.utmWaypoint = null;
    state.utmConflictCenter = null;
    state.utmAltitude = 120;
    state.utmCorridor = 'CORRIDOR-A';
    clearUtmConflictLayers();
    utmAlertBanner.classList.add('hidden');
    updateUtmUI();

    btnStart.textContent = "▶ Launch Delivery Sequence";
    btnStart.disabled = false;
    btnStart.classList.remove('disabled');
    btnEmergency.disabled = true;

    statusBadge.classList.add("hidden");
    noLandingBadge.classList.add('hidden');
    criticalAlert.classList.add('hidden');
    fpvCamera.classList.add('hidden');
    fpvLabel.textContent = "● REC FPV-ALPHA";
    coldchainAlertBanner.classList.add('hidden');
    relayHandoffBanner.classList.add('hidden');
    otpArrivalModal.classList.add('hidden');
    if (smartIntentFeedback) smartIntentFeedback.classList.add('hidden');

    speedBadge.innerHTML = `🚀 Speed: <b style="color:#fff">0 km/h</b>`;

    state.battery = 500.0;
    state.initialBattery = 500.0;
    state.totalDistance = 0;
    state.flightPath = [[state.droneLatLng[0], state.droneLatLng[1]]];
    trailPolyline.setLatLngs([]);
    predictedPolyline.setLatLngs([]);
    relayLeg1Polyline.setLatLngs([]);
    relayLeg2Polyline.setLatLngs([]);
    reroutePolyline.setLatLngs([]);
    if (utmCorridorPolyline) utmCorridorPolyline.setLatLngs([]);

    otpInput.value = '';
    otpModalInput.value = '';
    otpFeedback.textContent = "Tamper-proof box sealed until destination geofence.";
    otpFeedback.style.color = 'var(--text-muted)';

    generateNewOtp();
    updateWeatherUI();

    if (state.hospitals.length === 0) {
        fetchRealHospitals(state.droneLatLng[0], state.droneLatLng[1]);
        fetchRealWeather(state.droneLatLng[0], state.droneLatLng[1]);
    }

    state.currentSerial = "SR-ALPHA";
    if (state.finalTargetLatLng) {
        configureRoutePaths();
    }

    updateCargoUI();
    updateAedUI();
    updateColdChainUI();
    updateRelayUI();
    updateGeofenceStatus();
    updateTelemetryUI();
    updateImpactMetrics();
    renderMapObjects();
}

function populateCargoGrid() {
    cargoSelectionGrid.innerHTML = '';
    MEDICAL_CARGOS.forEach((c) => {
        const el = document.createElement('div');
        el.className = `cargo-option ${state.currentCargo.name === c.name ? 'selected' : ''}`;
        el.innerHTML = `
            <span class="c-opt-icon">${c.icon}</span>
            <div class="c-opt-details">
                <span class="c-opt-name">${c.name}</span>
                <span class="c-opt-meta">${c.type} | ${c.weight}</span>
            </div>
        `;
        el.onclick = () => {
            document.querySelectorAll('.cargo-option').forEach(n => n.classList.remove('selected'));
            el.classList.add('selected');
            state.currentCargo = c;
            state.aedMode = Boolean(c.isAed);
            updateCargoUI();
            updateAedUI();
        };
        cargoSelectionGrid.appendChild(el);
    });
}

function updateCargoUI() {
    const c = state.currentCargo;
    cargoName.textContent = c.name;
    cargoType.textContent = c.type;
    cargoIcon.textContent = c.icon;
    cargoWeight.textContent = c.weight;
    cargoPriority.textContent = c.priority;

    cargoPriority.className = "priority-tag";
    if (c.priority === 'CRITICAL' || c.priority === 'HIGH') {
        cargoPriority.classList.add('priority-high');
        cargoIcon.style.filter = "drop-shadow(0 0 10px var(--acc-red))";
    } else {
        cargoIcon.style.filter = "none";
    }
}

function emergencyLanding() {
    if (!state.playing && !state.awaitingOtpRelease) return;

    if (state.handoffTimeout) {
        clearTimeout(state.handoffTimeout);
        state.handoffTimeout = null;
    }
    state.handoffInProgress = false;
    state.awaitingOtpRelease = false;
    otpArrivalModal.classList.add('hidden');
    relayHandoffBanner.classList.add('hidden');

    setLog("EMERGENCY PROTOCOL: Landing Sequence Initiated.", "yellow");
    logMissionEvent("EMERGENCY", "Forced emergency landing executed");
    statusBadge.textContent = "EMERGENCY LANDING";
    statusBadge.classList.remove("hidden");

    if (state.aedMode && aedBystanderStatus) {
        aedBystanderStatus.textContent = "⚡ AED DELIVERED TO BYSTANDER — ADMINISTER HEART SHOCK NOW!";
        aedBystanderStatus.style.color = '#6ee7b7';
        aedSurvivalTag.textContent = "SHOCK READY ✓";
    }
    speak("Danger. Emergency protocols initiated. Forced landing executed.");
    fpvCamera.classList.add('hidden');

    if (droneMarker && droneMarker.getElement()) {
        droneMarker.getElement().classList.add('drone-landed');
    }

    stopSimulation();
}

btnEmergency.addEventListener('click', emergencyLanding);

function stopSimulation() {
    clearInterval(state.interval);
    state.playing = false;
    btnStart.disabled = true;
    btnStart.classList.add('disabled');
    btnEmergency.disabled = true;
    speedBadge.innerHTML = `🚀 Speed: <b style="color:#fff">0 km/h</b>`;

    if (state.missionStartTime) {
        const dur = Math.floor((Date.now() - state.missionStartTime) / 1000);
        state.flightTimeStr = formatDuration(dur);
    }

    const activeFinal = state.finalTargetLatLng || state.targetLatLng;
    if (activeFinal && state.startLatLng) {
        const sd = distanceKm(state.startLatLng, activeFinal);
        state.targetDistStr = sd.toFixed(2) + " KM";
    }

    recordMissionToHistory();
    setTimeout(showMissionReview, 1200);
}

function recordMissionToHistory() {
    const now = new Date();
    const timeStr = now.getHours().toString().padStart(2, '0') + ":" + now.getMinutes().toString().padStart(2, '0');

    let destName = "Unknown Sector";
    let destAddress = state.currentSectorLabel || "India";
    const activeFinal = state.finalTargetLatLng || state.targetLatLng;
    if (state.coldDiverted && state.divertHub) {
        destName = `${state.divertHub.name} (Cold Divert)`;
        destAddress = state.divertHub.address || destAddress;
    } else if (state.aedMode && state.patientSosPin) {
        destName = `Patient Cardiac SOS Pin`;
        destAddress = `Live GPS (${state.patientSosPin[0].toFixed(4)}, ${state.patientSosPin[1].toFixed(4)}), ${state.currentSectorLabel || 'India'}`;
    } else if (activeFinal && state.hospitals.length > 0) {
        const nearest = state.hospitals.reduce((prev, curr) => {
            const d1 = Math.abs(curr.lat - activeFinal[0]) + Math.abs(curr.lng - activeFinal[1]);
            const d2 = Math.abs(prev.lat - activeFinal[0]) + Math.abs(prev.lng - activeFinal[1]);
            return (d1 < d2) ? curr : prev;
        }, state.hospitals[0]);
        destName = nearest ? nearest.name : "Remote Grid";
        if (nearest && nearest.address) destAddress = nearest.address;
    }

    const startLocName = citySearchInput.value || "Base Station";
    const startCoords = `${state.centerLatLng[0].toFixed(4)}, ${state.centerLatLng[1].toFixed(4)}`;
    const endCoords = `${state.droneLatLng[0].toFixed(4)}, ${state.droneLatLng[1].toFixed(4)}`;

    const batteryUsed = state.initialBattery - state.battery;
    const efficiency = (state.totalDistance / (batteryUsed || 1)) * 100;
    let grade = "C";
    let color = "var(--acc-red)";
    if (efficiency > 2) { grade = "A+"; color = "var(--acc-green)"; }
    else if (efficiency > 1) { grade = "B"; color = "var(--acc-blue)"; }

    const deliveryModeLabel = state.deliveryMode === 'TETHER'
        ? 'Patient Home Tether Drop'
        : (state.deliveryMode === 'WINCH' ? 'Winch Drop' : 'Hospital Hub Landing');
    const relayLabel = (state.relayMode && !state.coldDiverted)
        ? `Relay (${state.relayHub ? state.relayHub.name : 'Hub'})`
        : 'Direct';
    const coldChainStatus = state.coldDiverted
        ? 'Excursion -> Diverted & Saved'
        : (state.tempSpikeActive ? `Excursion (${state.payloadTemp.toFixed(1)}°C)` : `Safe (${state.payloadTemp.toFixed(1)}°C)`);

    const record = {
        serial: state.currentSerial,
        time: timeStr,
        cargo: state.currentCargo.name,
        startLoc: startLocName,
        startCoords,
        dest: destName,
        destAddress,
        endCoords,
        status: statusBadge.textContent,
        isWin: statusBadge.textContent.includes("SUCCESS") || statusBadge.textContent.includes("SAVED") || statusBadge.textContent.includes("DELIVERED") || statusBadge.textContent.includes("LANDING"),
        dist: state.totalDistance.toFixed(2) + " KM",
        flightTimeStr: state.flightTimeStr || "00:00",
        targetDistStr: state.targetDistStr || "0.0 KM",
        efficiency: Math.min(100, efficiency * 20),
        grade,
        color,
        deliveryMode: deliveryModeLabel,
        relayInfo: relayLabel,
        coldChainStatus,
        otpVerified: state.otpVerified ? `Verified (${state.deliveryOtp})` : 'Not Released',
        timeSaved: state.lastTimeSavedStr || '--:--',
        events: [...state.missionEvents]
    };

    state.missionHistory.unshift(record);
    renderHistoryUI();
}

function renderHistoryUI() {
    if (state.missionHistory.length === 0) return;
    historyList.innerHTML = '';
    state.missionHistory.forEach((m, idx) => {
        const card = document.createElement('div');
        card.className = 'history-card';
        const stClass = m.isWin ? ((m.status.includes("SUCCESS") || m.status.includes("SAVED") || m.status.includes("DELIVERED")) ? 'status-win' : 'status-emergency') : 'status-fail';
        card.innerHTML = `
            <div class="h-header">
                <span class="h-serial">${m.serial}</span><span class="h-time">${m.time} LST</span>
            </div>
            <div class="h-body">
                Carried <b>${m.cargo}</b> (${m.deliveryMode} • ${m.relayInfo})<br>
                <div style="margin-top:4px; font-size:11px; color:#94a3b8;">
                    From: <b>${m.startLoc}</b> (${m.startCoords})<br>
                    To: <b>${m.dest}</b> (${m.endCoords})<br>
                    Address: <b>${escapeHtml(m.destAddress || '')}</b><br>
                    Cold-Chain: <b>${m.coldChainStatus}</b> | OTP: <b>${m.otpVerified}</b> | Saved: <b>${m.timeSaved}</b>
                </div>
            </div>
            <div style="display:flex; justify-content:space-between; align-items:center; margin-top:6px;">
                <div class="h-status ${stClass}">${m.status}</div>
                <button class="btn-review-history" data-index="${idx}" style="background:var(--acc-blue); border:none; color:#fff; border-radius:4px; font-size:11px; font-weight:800; cursor:pointer; padding:4px 10px;">REVIEW</button>
            </div>
        `;
        historyList.appendChild(card);
    });

    document.querySelectorAll('.btn-review-history').forEach(btn => {
        btn.addEventListener('click', (e) => {
            const idx = parseInt(e.target.getAttribute('data-index'));
            showMissionReview(idx);
        });
    });
}

function showMissionReview(historyIndex = 0) {
    state.currentReviewIndex = historyIndex;
    const rec = state.missionHistory[historyIndex];
    if (!rec) return;

    reviewStatus.textContent = rec.status;
    reviewDest.textContent = rec.destAddress ? `${rec.dest} — ${rec.destAddress}` : rec.dest;
    reviewDist.textContent = rec.dist;
    reviewTime.textContent = rec.flightTimeStr;
    reviewTrgtDist.textContent = rec.targetDistStr;

    reviewModeTag.textContent = rec.deliveryMode === 'Patient Home Tether Drop'
        ? '🎯 TETHER DROP'
        : (rec.deliveryMode === 'Winch Drop' ? '🪝 WINCH DROP' : '🛬 HUB LANDING');
    reviewColdTag.textContent = `❄️ ${rec.coldChainStatus}`;
    reviewSavedTag.textContent = `⚡ SAVED: ${rec.timeSaved}`;

    reviewGrade.textContent = rec.grade;
    reviewGrade.style.background = rec.color;
    reviewGrade.style.boxShadow = `0 0 20px ${rec.color}`;
    reviewBatteryBar.style.width = rec.efficiency + "%";

    const savedRating = rec.rating || 0;
    document.querySelectorAll('.star').forEach(s => {
        const sVal = parseInt(s.getAttribute('data-val'));
        if (sVal <= savedRating) {
            s.textContent = '★';
            s.style.color = '#facc15';
        } else {
            s.textContent = '☆';
            s.style.color = 'inherit';
        }
    });

    reviewModal.classList.remove('hidden');
}

document.querySelectorAll('.star').forEach(star => {
    star.addEventListener('click', (e) => {
        const val = parseInt(e.target.getAttribute('data-val'));
        document.querySelectorAll('.star').forEach(s => {
            const sVal = parseInt(s.getAttribute('data-val'));
            if (sVal <= val) {
                s.textContent = '★';
                s.style.color = '#facc15';
            } else {
                s.textContent = '☆';
                s.style.color = 'inherit';
            }
        });

        if (state.currentReviewIndex !== undefined && state.missionHistory[state.currentReviewIndex]) {
            state.missionHistory[state.currentReviewIndex].rating = val;
            renderHistoryUI();
        }

        speak(`Performance rated ${val} out of 5 stars`);
        setLog(`Operator rated mission ${val} stars.`, "yellow");
    });
});

btnReviewCloseActual.addEventListener('click', () => reviewModal.classList.add('hidden'));

if (btnExportLogs) {
    btnExportLogs.addEventListener('click', () => {
        if (state.missionHistory.length === 0) return setLog("Export Failed: No Sorties Logged.", "red");

        let csvStr = "Serial,Time,Cargo,Start,Destination,Destination_Address,Status,Path_Distance,Target_Distance,Flight_Time,Efficiency,Grade,AI_Rating,Delivery_Mode,Relay_Hop,Cold_Chain_Status,OTP_Verified,Time_Saved\n";
        state.missionHistory.forEach(rec => {
            const ratingStr = rec.rating ? `${rec.rating} Stars` : "Unrated";
            const safeAddr = (rec.destAddress || '').replace(/"/g, '""');
            csvStr += `"${rec.serial}",${rec.time},"${rec.cargo}","${rec.startLoc}","${rec.dest}","${safeAddr}","${rec.status}",${rec.dist},${rec.targetDistStr},${rec.flightTimeStr},${rec.efficiency.toFixed(1)}%,${rec.grade},${ratingStr},"${rec.deliveryMode}","${rec.relayInfo}","${rec.coldChainStatus}","${rec.otpVerified}","${rec.timeSaved}"\n`;
        });

        const blob = new Blob([csvStr], { type: 'text/csv' });
        const url = URL.createObjectURL(blob);
        const a = document.createElement('a');
        a.href = url;
        a.download = `SkyRoute_Mission_Logs.csv`;
        a.click();
        URL.revokeObjectURL(url);
        speak("Mission logs exported successfully.");
        setLog("Fleet Logs completely downloaded.", "green");
    });
}

function setControlMode(mode) {
    state.controlMode = mode;
    modeAiBtn.classList.toggle('active', mode === 'AI');
    modeManualBtn.classList.toggle('active', mode === 'MANUAL');
    dpadControls.classList.toggle('hidden', mode === 'AI');

    if (state.playing) {
        clearInterval(state.interval);
        if (mode === 'AI') {
            state.interval = setInterval(stepAISimulation, SIM_TICK_MS);
        }
    }
}

modeAiBtn.addEventListener('click', () => setControlMode('AI'));
modeManualBtn.addEventListener('click', () => setControlMode('MANUAL'));

// Pre-flight Cargo Loading Phase
btnStart.addEventListener('click', () => {
    if (btnStart.disabled) return;
    if (!state.playing) {
        if (!state.finalTargetLatLng) {
            setLog("Target sector not selected. Please lock destination first.", "yellow");
            speak("Target missing. Cannot authorize launch.");
            return;
        }
        populateCargoGrid();
        cargoModal.classList.remove('hidden');
    } else {
        state.playing = false;
        btnStart.textContent = "▶ Resume Link";
        clearInterval(state.interval);
    }
});

btnCancelCargo.addEventListener('click', () => cargoModal.classList.add('hidden'));

btnConfirmCargo.addEventListener('click', () => {
    cargoModal.classList.add('hidden');
    state.playing = true;
    state.missionStartTime = Date.now();
    state.startLatLng = [...state.droneLatLng];

    configureRoutePaths();
    logMissionEvent("LAUNCH", `Takeoff authorized with ${state.currentCargo.name} | Mode: ${state.deliveryMode} | Relay: ${state.relayMode ? 'ON' : 'OFF'}`);
    speak("Mission Authorized. Launch Sequence Started. Cargo locked inside geofence.");
    btnStart.textContent = "⏸ Pause Link";
    btnEmergency.disabled = false;

    fpvCamera.classList.remove('hidden');
    updateRelayUI();
    updateImpactMetrics();

    if (state.controlMode === 'AI') {
        state.interval = setInterval(stepAISimulation, SIM_TICK_MS);
    }
});

function getCurrentDroneSpeed() {
    if (state.weather === 'STORM') return DRONE_SPEED_STORM;
    if (state.weather === 'WIND') return DRONE_SPEED_WIND;
    return DRONE_SPEED_CLEAR;
}

function getGridCoords(lat, lng) {
    const dx = Math.round((lat - state.centerLatLng[0]) / GRID_STEP) + 15;
    const dy = Math.round((lng - state.centerLatLng[1]) / GRID_STEP) + 15;
    return [Math.max(0, Math.min(29, dx)), Math.max(0, Math.min(29, dy))];
}

async function stepAISimulation() {
    if (!state.playing || !state.targetLatLng || state.handoffInProgress || state.awaitingOtpRelease) return;

    const dlat = state.targetLatLng[0] - state.droneLatLng[0];
    const dlng = state.targetLatLng[1] - state.droneLatLng[1];
    const remainDistKm = Math.sqrt(dlat * dlat + dlng * dlng) * 111;

    const speedKmh = getCurrentDroneSpeed();
    const etaSeconds = Math.ceil((remainDistKm / speedKmh) * 3600);
    const etaStr = formatDuration(etaSeconds);

    const legTag = state.utmConflictActive
        ? `UTM ${state.utmCorridor} (${state.utmAltitude}m)`
        : (state.coldDiverted
            ? "Cold-Chain Divert"
            : (state.aedMode ? "AED Emergency Dispatch" : (state.relayMode ? (state.relayStage === 'LEG_2' ? "Relay Leg 2 (SR-BETA)" : "Relay Leg 1 (SR-ALPHA)") : "AI Pilot")));

    setLog(`${legTag}: ${remainDistKm.toFixed(2)} KM remaining | Leg ETA ${etaStr}`, state.coldDiverted ? "red" : "yellow");

    const kmPerTick = (speedKmh / 3600) * (SIM_TICK_MS / 1000);
    const degreesPerTick = kmPerTick / 111;
    const totalDelta = Math.sqrt(dlat * dlat + dlng * dlng);

    if (totalDelta < 0.00005) {
        moveDrone(dlat, dlng);
        return;
    }

    let moveLat = (dlat / totalDelta) * degreesPerTick;
    let moveLng = (dlng / totalDelta) * degreesPerTick;

    if (Math.abs(moveLat) > Math.abs(dlat)) moveLat = dlat;
    if (Math.abs(moveLng) > Math.abs(dlng)) moveLng = dlng;

    moveLat += (Math.random() - 0.5) * degreesPerTick * 0.08;
    moveLng += (Math.random() - 0.5) * degreesPerTick * 0.08;

    try {
        const [dx, dy] = getGridCoords(state.droneLatLng[0], state.droneLatLng[1]);
        const [tx, ty] = getGridCoords(state.targetLatLng[0], state.targetLatLng[1]);
        fetch('/predict', {
            method: 'POST',
            headers: { 'Content-Type': 'application/json' },
            body: JSON.stringify({
                drone_x: dx, drone_y: dy, target_x: tx, target_y: ty,
                battery: state.battery, urgency: state.currentCargo.urgency || 0.0
            })
        }).catch(() => { });
    } catch (e) { /* ignore */ }

    moveDrone(moveLat, moveLng);
}

// Manual Controls: Keyboard & D-Pad Buttons
document.addEventListener('keydown', (e) => {
    if (state.controlMode === 'MANUAL' && state.playing) {
        const step = 0.0005;
        if (e.key === 'ArrowUp') moveDrone(step, 0);
        if (e.key === 'ArrowDown') moveDrone(-step, 0);
        if (e.key === 'ArrowLeft') moveDrone(0, -step);
        if (e.key === 'ArrowRight') moveDrone(0, step);
    }
});

document.getElementById('btn-up').addEventListener('click', () => state.controlMode === 'MANUAL' && moveDrone(0.0005, 0));
document.getElementById('btn-down').addEventListener('click', () => state.controlMode === 'MANUAL' && moveDrone(-0.0005, 0));
document.getElementById('btn-left').addEventListener('click', () => state.controlMode === 'MANUAL' && moveDrone(0, -0.0005));
document.getElementById('btn-right').addEventListener('click', () => state.controlMode === 'MANUAL' && moveDrone(0, 0.0005));

// Swarm Fleet Click Handlers
fleetAlpha.addEventListener('click', () => { speak("Swarm target locked. SR-Alpha primary shuttle."); });
fleetBeta.addEventListener('click', () => {
    speak(state.relayMode ? "SR-Beta assigned to Relay-Hop Leg 2 range extension." : "Beta drone is on autonomous patrol.");
});
fleetGamma.addEventListener('click', () => { speak("Gamma drone is on standby reserve."); });

if (hospitalFilterInput) {
    hospitalFilterInput.addEventListener('input', renderHospitalDirectory);
}

if (hospitalTypeTabs) {
    hospitalTypeTabs.querySelectorAll('.htab').forEach(btn => {
        btn.addEventListener('click', () => {
            hospitalTypeTabs.querySelectorAll('.htab').forEach(b => b.classList.remove('active'));
            btn.classList.add('active');
            state.hospitalFilterType = btn.getAttribute('data-filter') || 'ALL';
            renderHospitalDirectory();
        });
    });
}

const consoleTabsEl = document.getElementById('console-tabs');
if (consoleTabsEl) {
    consoleTabsEl.querySelectorAll('.ctab').forEach(tabBtn => {
        tabBtn.addEventListener('click', () => {
            const targetId = tabBtn.getAttribute('data-tab');
            consoleTabsEl.querySelectorAll('.ctab').forEach(b => b.classList.remove('active'));
            document.querySelectorAll('.console-tab-pane').forEach(p => p.classList.remove('active'));
            tabBtn.classList.add('active');
            const pane = document.getElementById(targetId);
            if (pane) pane.classList.add('active');
        });
    });
}

const sidePanelEl = document.getElementById('side-panel');
const btnExtendSidebar = document.getElementById('btn-extend-sidebar');
const sidebarVResize = document.getElementById('sidebar-v-resize');

function setSidebarExtended(extended, customHeightPx = null) {
    if (!sidePanelEl || !btnExtendSidebar) return;
    document.body.classList.toggle('sidebar-v-extended', extended);
    btnExtendSidebar.classList.toggle('active', extended);
    btnExtendSidebar.textContent = extended ? '↕️ Compact' : '↕️ Extend';

    if (extended && customHeightPx) {
        sidePanelEl.style.minHeight = `${Math.max(480, Math.round(customHeightPx))}px`;
    } else {
        sidePanelEl.style.minHeight = '';
    }

    if (map && typeof map.invalidateSize === 'function') {
        setTimeout(() => map.invalidateSize(), 120);
    }
}

if (btnExtendSidebar) {
    btnExtendSidebar.addEventListener('click', () => {
        const isCurrentlyExtended = document.body.classList.contains('sidebar-v-extended');
        setSidebarExtended(!isCurrentlyExtended);
    });
}

if (sidebarVResize && sidePanelEl) {
    let isDraggingV = false;
    let startY = 0;
    let startH = 0;

    const startDrag = (clientY) => {
        isDraggingV = true;
        startY = clientY;
        startH = sidePanelEl.getBoundingClientRect().height;
        sidebarVResize.classList.add('dragging');
        document.body.style.userSelect = 'none';
    };

    const moveDrag = (clientY) => {
        if (!isDraggingV) return;
        const delta = clientY - startY;
        const nextH = startH + delta;
        if (nextH <= 560 && delta < -40) {
            setSidebarExtended(false);
        } else {
            setSidebarExtended(true, nextH);
        }
    };

    const endDrag = () => {
        if (!isDraggingV) return;
        isDraggingV = false;
        sidebarVResize.classList.remove('dragging');
        document.body.style.userSelect = '';
    };

    sidebarVResize.addEventListener('mousedown', (e) => {
        e.preventDefault();
        startDrag(e.clientY);
    });
    document.addEventListener('mousemove', (e) => moveDrag(e.clientY));
    document.addEventListener('mouseup', endDrag);

    sidebarVResize.addEventListener('touchstart', (e) => {
        if (e.touches[0]) startDrag(e.touches[0].clientY);
    }, { passive: true });
    document.addEventListener('touchmove', (e) => {
        if (isDraggingV && e.touches[0]) moveDrag(e.touches[0].clientY);
    }, { passive: true });
    document.addEventListener('touchend', endDrag);
}

// Draggable Vertical Partition Line (Resize Side Panel Width)
const sidebarPartitionResizer = document.getElementById('sidebar-partition-resizer');
if (sidebarPartitionResizer && sidePanelEl) {
    let isDraggingX = false;
    let startX = 0;
    let startW = 375;

    const startResizeX = (clientX) => {
        isDraggingX = true;
        startX = clientX;
        startW = sidePanelEl.getBoundingClientRect().width;
        sidebarPartitionResizer.classList.add('dragging');
        document.body.style.userSelect = 'none';
        document.body.style.cursor = 'ew-resize';
    };

    const moveResizeX = (clientX) => {
        if (!isDraggingX) return;
        const maxAllowed = Math.max(480, Math.floor((window.innerWidth || 1280) * 0.6));
        const nextW = Math.max(270, Math.min(maxAllowed, startW + (clientX - startX)));
        sidePanelEl.style.width = `${Math.round(nextW)}px`;
        if (map && typeof map.invalidateSize === 'function') {
            map.invalidateSize(false);
        }
    };

    const endResizeX = () => {
        if (!isDraggingX) return;
        isDraggingX = false;
        sidebarPartitionResizer.classList.remove('dragging');
        document.body.style.userSelect = '';
        document.body.style.cursor = '';
        if (map && typeof map.invalidateSize === 'function') {
            map.invalidateSize();
        }
    };

    sidebarPartitionResizer.addEventListener('mousedown', (e) => {
        e.preventDefault();
        startResizeX(e.clientX);
    });
    document.addEventListener('mousemove', (e) => moveResizeX(e.clientX));
    document.addEventListener('mouseup', endResizeX);

    sidebarPartitionResizer.addEventListener('touchstart', (e) => {
        if (e.touches[0]) startResizeX(e.touches[0].clientX);
    }, { passive: true });
    document.addEventListener('touchmove', (e) => {
        if (isDraggingX && e.touches[0]) moveResizeX(e.touches[0].clientX);
    }, { passive: true });
    document.addEventListener('touchend', endResizeX);

    sidebarPartitionResizer.addEventListener('dblclick', () => {
        sidePanelEl.style.width = '';
        if (map && typeof map.invalidateSize === 'function') {
            setTimeout(() => map.invalidateSize(), 80);
        }
    });
}

citySearchInput.addEventListener('keydown', (e) => {
    if (e.key === 'Enter') searchCity();
});

btnSearch.addEventListener('click', searchCity);
btnReset.addEventListener('click', initMission);

// --- GOOGLE MAPS PREVIEW MODAL (WITH RUNTIME / .ENV KEY + KEYLESS FALLBACK) ---
let runtimeGmapsEmbedKey = '';
let activeGmapsContext = null;
let activeGmapsMode = 'place';
let useGmapsApiKey = true;

async function loadPublicConfig() {
    try {
        const res = await fetch('/config');
        if (!res.ok) return;
        const cfg = await res.json();
        if (cfg && cfg.gmaps_embed_api_key) {
            runtimeGmapsEmbedKey = cfg.gmaps_embed_api_key.trim();
        }
    } catch (e) { /* running as static frontend without backend /config */ }
}

function getStoredGmapsKey() {
    try {
        const stored = localStorage.getItem('skyroute_gmaps_api_key');
        if (stored !== null && stored.trim()) {
            return stored.trim();
        }
        return runtimeGmapsEmbedKey;
    } catch (e) {
        return runtimeGmapsEmbedKey;
    }
}

function setStoredGmapsKey(val) {
    try {
        localStorage.setItem('skyroute_gmaps_api_key', (val || '').trim());
    } catch (e) { /* ignore storage errors */ }
}

function refreshGoogleMapsFrame() {
    if (!activeGmapsContext || !gmapsEmbedFrame) return;
    const { query, lat, lng } = activeGmapsContext;
    const q = query || (lat && lng ? `${lat},${lng}` : (state.currentSectorLabel || 'India'));
    const origin = `${state.droneLatLng[0]},${state.droneLatLng[1]}`;
    const apiKey = useGmapsApiKey ? ((gmapsApiKeyInput && gmapsApiKeyInput.value.trim()) || getStoredGmapsKey()) : '';

    btnGmapsPlace.classList.toggle('active', activeGmapsMode === 'place');
    btnGmapsDir.classList.toggle('active', activeGmapsMode === 'directions');

    if (apiKey) {
        if (activeGmapsMode === 'directions') {
            gmapsEmbedFrame.src = `https://www.google.com/maps/embed/v1/directions?key=${encodeURIComponent(apiKey)}&origin=${encodeURIComponent(origin)}&destination=${encodeURIComponent(q)}&mode=driving`;
        } else {
            gmapsEmbedFrame.src = `https://www.google.com/maps/embed/v1/place?key=${encodeURIComponent(apiKey)}&q=${encodeURIComponent(q)}`;
        }
    } else {
        // Keyless Google Maps Embed fallback so preview works even before Maps Embed API is enabled
        if (activeGmapsMode === 'directions') {
            gmapsEmbedFrame.src = `https://maps.google.com/maps?saddr=${encodeURIComponent(origin)}&daddr=${encodeURIComponent(q)}&output=embed`;
        } else {
            gmapsEmbedFrame.src = `https://maps.google.com/maps?q=${encodeURIComponent(q)}&z=16&output=embed`;
        }
    }

    if (gmapsExternalLink) {
        gmapsExternalLink.href = activeGmapsMode === 'directions'
            ? `https://www.google.com/maps/dir/?api=1&origin=${encodeURIComponent(origin)}&destination=${encodeURIComponent(q)}`
            : `https://www.google.com/maps/search/?api=1&query=${encodeURIComponent(q)}`;
    }
}

function openGoogleMapsPreview({ title, subtitle, query, lat, lng, mode = 'place' }) {
    activeGmapsContext = { title, subtitle, query, lat, lng };
    activeGmapsMode = mode;

    if (gmapsModalTitle) gmapsModalTitle.textContent = title || 'GOOGLE MAPS PREVIEW';
    if (gmapsModalSubtitle) gmapsModalSubtitle.textContent = subtitle || (lat && lng ? `${lat.toFixed(5)}, ${lng.toFixed(5)}` : state.currentSectorLabel);
    if (gmapsApiKeyInput && !gmapsApiKeyInput.value) {
        gmapsApiKeyInput.value = getStoredGmapsKey();
    }

    refreshGoogleMapsFrame();
    if (gmapsPreviewModal) gmapsPreviewModal.classList.remove('hidden');
}

window.openHospitalInGoogleMaps = function (name, address, lat, lng) {
    openGoogleMapsPreview({
        title: name,
        subtitle: address,
        query: `${name}, ${address}`,
        lat,
        lng
    });
};

function previewCurrentTargetInGoogleMaps() {
    const target = state.finalTargetLatLng || state.targetLatLng;
    const typed = (smartLocationInput && smartLocationInput.value.trim()) || '';
    if (target) {
        const matched = state.hospitals.find(h =>
            Math.abs(h.lat - target[0]) < 0.0003 && Math.abs(h.lng - target[1]) < 0.0003
        );
        if (matched) {
            openGoogleMapsPreview({
                title: matched.name,
                subtitle: matched.address,
                query: `${matched.name}, ${matched.address}`,
                lat: matched.lat,
                lng: matched.lng
            });
            return;
        }
        openGoogleMapsPreview({
            title: state.aedMode ? '112 Cardiac Patient Location' : 'Locked Target Location',
            subtitle: `${target[0].toFixed(5)}, ${target[1].toFixed(5)}`,
            query: `${target[0]},${target[1]}`,
            lat: target[0],
            lng: target[1]
        });
        return;
    }

    const q = typed || `${citySearchInput.value || 'Shimla'}, India`;
    openGoogleMapsPreview({
        title: typed || (citySearchInput.value || 'India Sector'),
        subtitle: state.currentSectorLabel,
        query: q,
        lat: state.droneLatLng[0],
        lng: state.droneLatLng[1]
    });
}

if (btnGmapsClose) btnGmapsClose.addEventListener('click', () => gmapsPreviewModal.classList.add('hidden'));
if (btnGmapsPlace) btnGmapsPlace.addEventListener('click', () => { activeGmapsMode = 'place'; refreshGoogleMapsFrame(); });
if (btnGmapsDir) btnGmapsDir.addEventListener('click', () => { activeGmapsMode = 'directions'; refreshGoogleMapsFrame(); });
if (btnGmapsSaveKey) {
    btnGmapsSaveKey.addEventListener('click', () => {
        useGmapsApiKey = Boolean(gmapsApiKeyInput.value.trim());
        setStoredGmapsKey(gmapsApiKeyInput.value);
        refreshGoogleMapsFrame();
        setLog(useGmapsApiKey ? 'Google Maps Embed API Key saved.' : 'Cleared API key (using free preview).', 'green');
    });
}
if (btnGmapsFree) {
    btnGmapsFree.addEventListener('click', () => {
        useGmapsApiKey = false;
        refreshGoogleMapsFrame();
        setLog('Switched Google Maps Preview to Free Keyless Mode.', 'green');
    });
}
if (btnGmapsSmart) btnGmapsSmart.addEventListener('click', previewCurrentTargetInGoogleMaps);
if (btnGmapsTarget) btnGmapsTarget.addEventListener('click', previewCurrentTargetInGoogleMaps);

window.onload = () => {
    loadPublicConfig();
    initMap();
    initMission();
    speak("Operations Console Online. System initializing.");
};
