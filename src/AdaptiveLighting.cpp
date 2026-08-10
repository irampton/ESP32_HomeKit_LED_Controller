#define ADAPTIVE_LIGHTING_DEFINE_CHARACTERISTICS
#include "AdaptiveLighting.h"

#include <algorithm>
#include <cstring>
#include <Preferences.h>
#include <WiFi.h>
#include <sys/time.h>
#include <time.h>

namespace {

constexpr uint8_t TAG_READ_TRANSITION = 0x01;
constexpr uint8_t TAG_UPDATE_TRANSITION = 0x02;
constexpr char NVS_NAMESPACE[] = "CHAR";
constexpr char NVS_KEY[] = "ADAPT_SCHED";
constexpr uint32_t PERSISTENCE_MAGIC = 0x41514C54;    // "AQLT"
constexpr uint16_t PERSISTENCE_VERSION = 1;
constexpr uint64_t APPLE_TO_UNIX_EPOCH_MS = 978307200000ULL;
constexpr uint64_t MIN_VALID_UNIX_MS = 1704067200000ULL;    // 2024-01-01
constexpr uint64_t MAX_SCHEDULE_AGE_MS = 36ULL * 60 * 60 * 1000;

struct __attribute__((packed)) PersistedScheduleHeader {
    uint32_t magic;
    uint16_t version;
    uint16_t headerSize;
    uint64_t receiptUnixMs;
    uint32_t configurationSize;
    uint32_t checksum;
};

uint32_t checksum( const uint8_t *data, size_t length, uint64_t receiptUnixMs ) {
    uint32_t value = 2166136261U;
    for( size_t i = 0; i < length; ++i ) {
        value = ( value ^ data[i] ) * 16777619U;
    }
    value = ( value ^ static_cast<uint32_t>( receiptUnixMs )) * 16777619U;
    return ( value ^ static_cast<uint32_t>( receiptUnixMs >> 32 )) * 16777619U;
}

uint64_t unixTimeMs() {
    timeval now{};
    gettimeofday( &now, nullptr );
    return static_cast<uint64_t>( now.tv_sec ) * 1000ULL + now.tv_usec / 1000ULL;
}

uint64_t readUInt64LE( const std::vector<uint8_t> &bytes ) {
    uint64_t value = 0;
    const size_t length = std::min( bytes.size(), sizeof( value ));
    for( size_t i = 0; i < length; ++i ) {
        value |= static_cast<uint64_t>( bytes[i] ) << ( i * 8 );
    }
    return value;
}

uint32_t readUInt( const TLV8 &tlv, uint8_t tag, uint32_t fallback = 0 ) {
    auto item = tlv.find( tag );
    return item == tlv.end() ? fallback : item->getVal<uint32_t>();
}

std::vector<uint8_t> readBytes( const TLV8 &tlv, uint8_t tag ) {
    auto item = tlv.find( tag );
    if( item == tlv.end()) {
        return {};
    }
    return std::vector<uint8_t>( item->get(), item->get() + item->getLen());
}

float readFloat( const TLV8 &tlv, uint8_t tag ) {
    auto item = tlv.find( tag );
    if( item == tlv.end() || item->getLen() != sizeof( float )) {
        return 0.0f;
    }

    uint32_t bits = item->getVal<uint32_t>();
    float value;
    memcpy( &value, &bits, sizeof( value ));
    return value;
}

bool unpackItem( const TLV8 &parent, uint8_t tag, TLV8 &child ) {
    auto item = parent.find( tag );
    return item != parent.end() && child.unpack( item ) == 0;
}

}    // namespace

AdaptiveLightingController::AdaptiveLightingController( SpanCharacteristic *brightness,
                                                        SpanCharacteristic *colorTemperature,
                                                        LEDController *ledController )
    : brightness( brightness ), colorTemperature( colorTemperature ), ledController( ledController ) {
    supportedConfiguration =
        new Characteristic::SupportedCharacteristicValueTransitionConfiguration();
    transitionControl = new Characteristic::CharacteristicValueTransitionControl();
    activeTransitionCount = new Characteristic::CharacteristicValueActiveTransitionCount( 0 );
    buildSupportedConfiguration();
    loadSchedule();
}

SpanCharacteristic *AdaptiveLightingController::transitionControlCharacteristic() const {
    return transitionControl;
}

void AdaptiveLightingController::buildSupportedConfiguration() {
    TLV8 brightnessConfiguration;
    brightnessConfiguration.add( 0x01, brightness->getIID());
    brightnessConfiguration.add( 0x02, 0x01 );

    TLV8 temperatureConfiguration;
    temperatureConfiguration.add( 0x01, colorTemperature->getIID());
    temperatureConfiguration.add( 0x02, 0x02 );

    TLV8 supported;
    supported.add( 0x01, brightnessConfiguration );
    supported.add( 0x00 );
    supported.add( 0x01, temperatureConfiguration );
    supportedConfiguration->setTLV( supported, false );
}

bool AdaptiveLightingController::handleTransitionControlWrite() {
    TLV8 request;
    if( transitionControl->getNewTLV( request ) == 0 ) {
        LOG0( "Adaptive Lighting: transition request was empty or invalid TLV8\n" );
        return false;
    }

    if( request.find( TAG_UPDATE_TRANSITION ) != request.end()) {
        if( !parseTransitionUpdate( request )) {
            LOG0( "Adaptive Lighting: could not parse transition update\n" );
            return false;
        }
        setControlResponse( TAG_UPDATE_TRANSITION, active );
        return true;
    }

    if( request.find( TAG_READ_TRANSITION ) != request.end()) {
        setControlResponse( TAG_READ_TRANSITION );
        return true;
    }

    LOG0( "Adaptive Lighting: unsupported transition-control request\n" );
    return false;
}

bool AdaptiveLightingController::parseTransitionUpdate( const TLV8 &request,
                                                        uint32_t initialElapsedMs,
                                                        bool persist ) {
    TLV8 update;
    TLV8 configuration;
    if( !unpackItem( request, TAG_UPDATE_TRANSITION, update ) ||
        !unpackItem( update, 0x01, configuration )) {
        LOG0( "Adaptive Lighting: missing update configuration\n" );
        return false;
    }

    const uint32_t targetIID = readUInt( configuration, 0x01 );
    if( targetIID != colorTemperature->getIID()) {
        LOG0( "Adaptive Lighting: target IID %lu does not match ColorTemperature IID %lu\n",
              static_cast<unsigned long>( targetIID ),
              static_cast<unsigned long>( colorTemperature->getIID()));
        return false;
    }

    // A configuration containing only the target IID disables the transition.
    if( configuration.find( 0x03 ) == configuration.end()) {
        disable();
        return true;
    }

    TLV8 parameters;
    TLV8 curveConfiguration;
    if( !unpackItem( configuration, 0x02, parameters ) ||
        !unpackItem( configuration, 0x05, curveConfiguration )) {
        LOG0( "Adaptive Lighting: missing parameters or transition curve\n" );
        return false;
    }

    std::vector<TransitionPoint> parsedCurve;
    for( auto item = curveConfiguration.begin(); item != curveConfiguration.end(); ++item ) {
        if( item->getTag() != 0x01 ) {
            continue;
        }

        TLV8 entry;
        if( entry.unpack( item ) != 0 ) {
            LOG0( "Adaptive Lighting: malformed curve entry\n" );
            return false;
        }

        TransitionPoint point{
            readFloat( entry, 0x02 ),
            readFloat( entry, 0x01 ),
            readUInt( entry, 0x03 ),
            0,
        };

        // Apple's duration field belongs to the preceding point in the curve.
        if( !parsedCurve.empty()) {
            parsedCurve.back().durationMs = readUInt( entry, 0x04 );
        }
        parsedCurve.push_back( point );
    }

    TLV8 multiplierRange;
    if( !unpackItem( curveConfiguration, 0x03, multiplierRange ) || parsedCurve.size() < 2 ) {
        LOG0( "Adaptive Lighting: missing brightness range or insufficient curve points\n" );
        return false;
    }

    curve = std::move( parsedCurve );
    activeConfiguration.resize( configuration.pack_size());
    configuration.pack( activeConfiguration.data());
    transitionId = readBytes( parameters, 0x01 );
    transitionStart = readBytes( parameters, 0x02 );
    transitionId3 = readBytes( parameters, 0x03 );
    adjustmentIID = readUInt( curveConfiguration, 0x02 );
    minAdjustment = readUInt( multiplierRange, 0x01, 0 );
    maxAdjustment = readUInt( multiplierRange, 0x02, 100 );
    updateIntervalMs = readUInt( configuration, 0x06, 60000 );
    notifyIntervalMs = readUInt( configuration, 0x08, 600000 );

    if( adjustmentIID != brightness->getIID() || transitionId.empty() || transitionStart.empty()) {
        LOG0( "Adaptive Lighting: invalid brightness IID or transition identifiers\n" );
        disable();
        return false;
    }

    if( persist ) {
        restorePending = false;

        // Home's transition start is an Apple-epoch timestamp.  It provides a
        // useful initial wall clock on installations that have not yet synced
        // time independently.
        if( unixTimeMs() < MIN_VALID_UNIX_MS && transitionStart.size() == 8 ) {
            const uint64_t unixMs = readUInt64LE( transitionStart ) + APPLE_TO_UNIX_EPOCH_MS;
            timeval homeTime{
                static_cast<time_t>( unixMs / 1000ULL ),
                static_cast<suseconds_t>(( unixMs % 1000ULL ) * 1000ULL ),
            };
            settimeofday( &homeTime, nullptr );
        }
        transitionReceiptUnixMs = unixTimeMs();
    }

    transitionReceivedMs = millis() - initialElapsedMs;
    lastUpdateMs = transitionReceivedMs - updateIntervalMs;
    lastNotifyMs = transitionReceivedMs;
    active = true;
    activeTransitionCount->setVal( 1 );
    applyCurrentTemperature( false );
    if( persist ) {
        saveSchedule();
    }
    LOG0( "Adaptive Lighting: enabled with %u curve points\n",
          static_cast<unsigned>( curve.size()));
    return true;
}

void AdaptiveLightingController::setControlResponse( uint8_t responseTag, bool activationResponse ) {
    TLV8 response;

    if( active && responseTag == TAG_READ_TRANSITION ) {
        response.add( responseTag, activeConfiguration.size(), activeConfiguration.data());
    } else if( active ) {
        TLV8 parameters;
        parameters.add( 0x01, transitionId.size(), transitionId.data());
        parameters.add( 0x02, transitionStart.size(), transitionStart.data());
        if( !transitionId3.empty()) {
            parameters.add( 0x03, transitionId3.size(), transitionId3.data());
        }

        TLV8 status;
        status.add( 0x01, colorTemperature->getIID());
        status.add( 0x02, parameters );
        status.add( 0x03,
                    static_cast<uint64_t>( activationResponse ? 0 : millis() - transitionReceivedMs ));

        TLV8 statusContainer;
        statusContainer.add( 0x01, status );
        response.add( responseTag, statusContainer );
    } else {
        response.add( responseTag );
    }

    // Transition Control has write-response permission, so this value is returned
    // directly to the Home hub that sent the schedule.
    transitionControl->setTLV( response, false );
    writeResponsePending = true;
}

void AdaptiveLightingController::setCurrentStatus() {
    TLV8 statusContainer;
    if( active ) {
        TLV8 parameters;
        parameters.add( 0x01, transitionId.size(), transitionId.data());
        parameters.add( 0x02, transitionStart.size(), transitionStart.data());
        if( !transitionId3.empty()) {
            parameters.add( 0x03, transitionId3.size(), transitionId3.data());
        }

        TLV8 status;
        status.add( 0x01, colorTemperature->getIID());
        status.add( 0x02, parameters );
        status.add( 0x03, static_cast<uint64_t>( millis() - transitionReceivedMs ));
        statusContainer.add( 0x01, status );
    }
    transitionControl->setTLV( statusContainer, false );
}

void AdaptiveLightingController::disable() {
    if( active ) {
        active = false;
        activeTransitionCount->setVal( 0 );
        LOG0( "Adaptive Lighting: disabled\n" );
    }
    curve.clear();
    activeConfiguration.clear();
    transitionId.clear();
    transitionStart.clear();
    transitionId3.clear();
    restorePending = false;
    transitionReceiptUnixMs = 0;
    clearSavedSchedule();
}

void AdaptiveLightingController::brightnessChanged() {
    if( active ) {
        applyCurrentTemperature( false );
    }
}

void AdaptiveLightingController::loop() {
    if( writeResponsePending ) {
        writeResponsePending = false;
        setCurrentStatus();
    }

    if( restorePending ) {
        finishPendingRestore();
    }

    if( !active || millis() - lastUpdateMs < updateIntervalMs ) {
        return;
    }

    lastUpdateMs = millis();
    const bool notify = millis() - lastNotifyMs >= notifyIntervalMs;
    applyCurrentTemperature( notify );
    if( notify ) {
        lastNotifyMs = millis();
    }
}

void AdaptiveLightingController::applyCurrentTemperature( bool notifyHomeKit ) {
    if( !active || curve.size() < 2 ) {
        return;
    }

    const uint32_t elapsed = millis() - transitionReceivedMs;
    uint64_t pointTime = curve.front().transitionMs;
    float temperature = curve.front().temperatureMired;
    float adjustment = curve.front().brightnessAdjustment;
    bool found = false;

    for( size_t i = 0; i + 1 < curve.size(); ++i ) {
        const TransitionPoint &lower = curve[i];
        const TransitionPoint &upper = curve[i + 1];
        const uint64_t holdEnd = pointTime + lower.durationMs;
        const uint64_t transitionEnd = holdEnd + upper.transitionMs;

        if( elapsed <= holdEnd ) {
            temperature = lower.temperatureMired;
            adjustment = lower.brightnessAdjustment;
            found = true;
            break;
        }

        if( elapsed <= transitionEnd ) {
            const float progress = upper.transitionMs == 0
                                       ? 1.0f
                                       : static_cast<float>( elapsed - holdEnd ) / upper.transitionMs;
            temperature = lower.temperatureMired +
                          ( upper.temperatureMired - lower.temperatureMired ) * progress;
            adjustment = lower.brightnessAdjustment +
                         ( upper.brightnessAdjustment - lower.brightnessAdjustment ) * progress;
            found = true;
            break;
        }

        pointTime = transitionEnd;
    }

    if( !found ) {
        disable();
        return;
    }

    const int brightnessValue = std::clamp( brightness->getVal(),
                                            static_cast<int>( minAdjustment ),
                                            static_cast<int>( maxAdjustment ));
    const int minMired = ( 1000000 + TEMP_MAX - 1 ) / TEMP_MAX;
    const int maxMired = 1000000 / TEMP_MIN;
    const int mired = std::clamp(
        static_cast<int>( lroundf( temperature + adjustment * brightnessValue )),
        minMired,
        maxMired );

    colorTemperature->setVal( mired, notifyHomeKit );
    ledController->setColorTemperature( 1000000 / mired );
}

void AdaptiveLightingController::saveSchedule() {
    if( activeConfiguration.empty() || transitionReceiptUnixMs < MIN_VALID_UNIX_MS ) {
        LOG0( "Adaptive Lighting: schedule active but wall clock is unavailable; not persisted\n" );
        return;
    }

    PersistedScheduleHeader header{
        PERSISTENCE_MAGIC,
        PERSISTENCE_VERSION,
        sizeof( PersistedScheduleHeader ),
        transitionReceiptUnixMs,
        static_cast<uint32_t>( activeConfiguration.size()),
        checksum( activeConfiguration.data(), activeConfiguration.size(), transitionReceiptUnixMs ),
    };

    std::vector<uint8_t> record( sizeof( header ) + activeConfiguration.size());
    memcpy( record.data(), &header, sizeof( header ));
    memcpy( record.data() + sizeof( header ), activeConfiguration.data(), activeConfiguration.size());

    Preferences preferences;
    if( preferences.begin( NVS_NAMESPACE, false ) &&
        preferences.putBytes( NVS_KEY, record.data(), record.size()) == record.size()) {
        LOG0( "Adaptive Lighting: saved schedule (%u bytes)\n",
              static_cast<unsigned>( activeConfiguration.size()));
    } else {
        LOG0( "Adaptive Lighting: failed to save schedule\n" );
    }
    preferences.end();
}

void AdaptiveLightingController::loadSchedule() {
    Preferences preferences;
    if( !preferences.begin( NVS_NAMESPACE, true )) {
        return;
    }

    const size_t recordSize = preferences.getBytesLength( NVS_KEY );
    if( recordSize < sizeof( PersistedScheduleHeader )) {
        preferences.end();
        return;
    }

    std::vector<uint8_t> record( recordSize );
    const size_t bytesRead = preferences.getBytes( NVS_KEY, record.data(), record.size());
    preferences.end();

    PersistedScheduleHeader header{};
    memcpy( &header, record.data(), sizeof( header ));
    const uint8_t *configuration = record.data() + sizeof( header );
    const bool valid = bytesRead == recordSize &&
                       header.magic == PERSISTENCE_MAGIC &&
                       header.version == PERSISTENCE_VERSION &&
                       header.headerSize == sizeof( PersistedScheduleHeader ) &&
                       header.configurationSize == recordSize - sizeof( PersistedScheduleHeader ) &&
                       header.receiptUnixMs >= MIN_VALID_UNIX_MS &&
                       header.checksum == checksum( configuration,
                                                    header.configurationSize,
                                                    header.receiptUnixMs );
    if( !valid ) {
        LOG0( "Adaptive Lighting: discarded invalid saved schedule\n" );
        clearSavedSchedule();
        return;
    }

    transitionReceiptUnixMs = header.receiptUnixMs;

    TLV8 update;
    update.add( 0x01, header.configurationSize, configuration );
    TLV8 request;
    request.add( TAG_UPDATE_TRANSITION, update );
    if( !parseTransitionUpdate( request, 0, false )) {
        LOG0( "Adaptive Lighting: discarded unreadable saved schedule\n" );
        clearSavedSchedule();
        return;
    }

    restorePending = true;
    LOG0( "Adaptive Lighting: loaded saved schedule; waiting for wall clock\n" );
}

void AdaptiveLightingController::finishPendingRestore() {
    const uint64_t now = unixTimeMs();
    if( now < MIN_VALID_UNIX_MS ) {
        if( !timeSyncStarted && WiFi.status() == WL_CONNECTED ) {
            configTime( 0, 0, "time.apple.com", "pool.ntp.org" );
            timeSyncStarted = true;
            LOG0( "Adaptive Lighting: started wall-clock synchronization\n" );
        }
        return;
    }

    if( now < transitionReceiptUnixMs || now - transitionReceiptUnixMs > MAX_SCHEDULE_AGE_MS ) {
        LOG0( "Adaptive Lighting: saved schedule has expired\n" );
        disable();
        return;
    }

    const uint64_t elapsed = now - transitionReceiptUnixMs;
    transitionReceivedMs = millis() - static_cast<uint32_t>( elapsed );
    lastUpdateMs = millis() - updateIntervalMs;
    lastNotifyMs = millis();
    restorePending = false;
    applyCurrentTemperature( false );
    setCurrentStatus();
    LOG0( "Adaptive Lighting: resumed saved schedule at %llu ms\n", elapsed );
}

void AdaptiveLightingController::clearSavedSchedule() {
    Preferences preferences;
    if( preferences.begin( NVS_NAMESPACE, false )) {
        preferences.remove( NVS_KEY );
    }
    preferences.end();
}
