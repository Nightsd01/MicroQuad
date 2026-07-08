//
//  GPSController.swift
//  QuadController
//
//  Created by Brad Hesse on 7/30/25.
//

import Foundation
import CoreLocation
import Combine

// MARK: - GPS Ephemeris Data Structures

/// Represents GPS ephemeris data compatible with Quectel L96-M33 (MTK chipset)
struct MTKEphemerisData: Codable {
    let timestamp: Date
    let epoData: Data  // Raw QEPO binary data for MTK chipset (Unified QEPO)
    let validityHours: Int  // QEPO data validity period in hours
}

/// Header for GPS startup fix data sent to firmware
/// Layout (little-endian):
/// - latitude:  8 bytes (Double)
/// - longitude: 8 bytes (Double)
/// - timestamp: 8 bytes (Double, seconds since 1970)
struct GPSStartupFixHeader {
    let latitude: Double
    let longitude: Double
    let timestamp: Double

    func toData() -> Data {
        var d = Data()
        func appendLE(_ value: Double) {
            var bits = value.bitPattern.littleEndian
            withUnsafeBytes(of: &bits) { d.append(contentsOf: $0) }
        }
        appendLE(latitude)
        appendLE(longitude)
        appendLE(timestamp)
        return d
    }
}

/// End-to-end QEPO assist status shown in the UI.
/// .confirmed means the quadcopter's GPS module acknowledged every EPO
/// record - not merely that the bytes left the phone.
enum QEPOState {
    case undetermined       // no attempt yet / reset on disconnect
    case downloading        // fetching QEPO from MediaTek
    case uploading          // transmitting to drone / drone applying to GPS module
    case confirmed          // firmware reported all records ACKed by the L96
    case failed             // download, transmit, or module-side application failed
}

// MARK: - GPS Controller

class GPSController: NSObject, ObservableObject {

    static let shared = GPSController()

    // MARK: - Published Properties
    @Published var currentLocation: CLLocation?
    @Published var authorizationStatus: CLAuthorizationStatus = .notDetermined
    @Published var isDownloadingEphemeris: Bool = false
    @Published var lastEphemerisUpdate: Date?
    @Published var ephemerisData: MTKEphemerisData?
    @Published var errorMessage: String?
    @Published var downloadProgress: Double = 0.0
    @Published var qepoState: QEPOState = .undetermined
    
    // MARK: - Private Properties
    private let locationManager = CLLocationManager()
    private var cancellables = Set<AnyCancellable>()
    private let ephemerisUpdateInterval: TimeInterval = 3600 * 3 // 3 hours for QEPO data (6hr validity, update at 3hr)
    private var hasAttemptedDownload = false  // Track if we've already tried downloading
    private var bleController: BLEController?  // Reference to BLE controller for transmission
    private var hasTransmittedEphemeris = false  // Track if we've already sent data to current connection
    private var qepoConfirmationWatchdog: Timer?  // fails the state if firmware never confirms
    
    // MediaTek QEPO server URLs for Unified QEPO (6-hour validity)
    // QG_R.DAT contains GPS + GLONASS data for quick startup.
    // NOTE (2026-07): epodownload.mediatek.com returns 403 (dead);
    // wepodownload.mediatek.com works and serves HTTPS - listed first.
    private let mtkQEPOServers = [
        "https://wepodownload.mediatek.com/QG_R.DAT",   // GPS + GLONASS QEPO (primary)
        "https://epodownload.mediatek.com/QG_R.DAT",    // GPS + GLONASS QEPO (alternate)
        "https://wepodownload.mediatek.com/QGPS.DAT",   // GPS-only QEPO (fallback)
        "https://epodownload.mediatek.com/QGPS.DAT"     // GPS-only QEPO (fallback alternate)
    ]
    
    // Quectel's AGPS server (requires authentication in production)
    private let quectelAGPSServer = "http://agps.quectel.com:2621/getfile.aspx"
    
    // MARK: - Initialization
    private override init() {
        super.init()
        setupLocationManager()
    }
    
    // MARK: - Public Methods
    
    /// Requests location permissions and starts location updates
    func requestLocationPermission() {
        switch authorizationStatus {
        case .notDetermined:
            print("Requesting location authorization")
            locationManager.requestWhenInUseAuthorization()
            break
        case .restricted, .denied:
            errorMessage = "Location access is restricted or denied. Please enable in Settings."
            print("Failed to get QEPO data for GPS: \(errorMessage ?? "Unknown error")")
            break
        case .authorizedWhenInUse, .authorizedAlways:
            startLocationUpdates()
            break
        @unknown default:
            errorMessage = "Unknown authorization status"
            print("Failed to get QEPO data for GPS: \(errorMessage ?? "Unknown error")")
            break
        }
    }
    
    /// Downloads GPS ephemeris data (QEPO format) for Quectel L96-M33
    /// - Parameter force: If true, downloads even if data was already downloaded this session
    func downloadEphemerisData(force: Bool = false) {
        // Check if we already have valid data and haven't forced a download
        if !force && hasAttemptedDownload && isQEPODataValid() {
            print("QEPO data already downloaded and still valid, skipping download")
            return
        }
        
        // Check if we're already downloading
        if isDownloadingEphemeris {
            print("QEPO download already in progress")
            return
        }
        
        // Request location permission if needed (required for ephemeris data context)
        if authorizationStatus == .notDetermined {
            print("Requesting location permission for GPS ephemeris data...")
            requestLocationPermission()
        }
        
        hasAttemptedDownload = true
        isDownloadingEphemeris = true
        errorMessage = nil
        downloadProgress = 0.0
        setQEPOState(.downloading)

        Task {
            do {
                // Try primary MTK QEPO server first
                let ephemeris = try await fetchMTKQEPOData()

                await MainActor.run {
                    self.ephemerisData = ephemeris
                    self.lastEphemerisUpdate = Date()
                    self.isDownloadingEphemeris = false
                    self.downloadProgress = 1.0

                    // Downloaded but not yet delivered to the drone; the
                    // transmit path promotes this to .uploading if it fires
                    self.qepoState = .undetermined

                    // Check if we should transmit immediately
                    self.onEphemerisDownloadComplete()
                }

                print("Successfully downloaded QEPO data: \(ephemeris.epoData.count) bytes")

            } catch {
                await MainActor.run {
                    self.errorMessage = "Failed to download QEPO data: \(error.localizedDescription)"
                    self.isDownloadingEphemeris = false
                    self.downloadProgress = 0.0
                    self.qepoState = .failed
                }
            }
        }
    }
    
    /// Downloads ephemeris data from Quectel's AGPS server (requires credentials)
    func downloadQuectelAGPSData(username: String, password: String) {
        isDownloadingEphemeris = true
        errorMessage = nil
        
        Task {
            do {
                let agpsData = try await fetchQuectelAGPSData(username: username, password: password)
                
                await MainActor.run {
                    self.ephemerisData = agpsData
                    self.lastEphemerisUpdate = Date()
                    self.isDownloadingEphemeris = false
                }
                
            } catch {
                await MainActor.run {
                    self.errorMessage = "Failed to download Quectel AGPS data: \(error.localizedDescription)"
                    self.isDownloadingEphemeris = false
                }
            }
        }
    }
    
    /// Checks if ephemeris data needs updating based on age
    func shouldUpdateEphemerisData() -> Bool {
        guard let lastUpdate = lastEphemerisUpdate else { return true }
        return Date().timeIntervalSince(lastUpdate) > ephemerisUpdateInterval
    }
    
    /// Returns QEPO data ready for transmission to L96-M33 via PMTK commands
    func getEPODataForL96() -> Data? {
        return ephemerisData?.epoData
    }
    
    // NOTE: PMTK command generation lives in the firmware (GPSService), which
    // implements the spec-exact Host EPO sequence: PMTK740 (time), PMTK741
    // (position), then one PMTK721 per 72-byte satellite record, each
    // serialized on its PMTK001 ACK. The app only ships the raw QEPO bytes.

    // MARK: - Private Methods
    
    private func setupLocationManager() {
        locationManager.delegate = self
        locationManager.desiredAccuracy = kCLLocationAccuracyBest
        locationManager.distanceFilter = 100 // Update every 100 meters
        
        // Check initial authorization status
        authorizationStatus = locationManager.authorizationStatus
    }
    
    private func startLocationUpdates() {
        locationManager.startUpdatingLocation()
    }
    
    private func stopLocationUpdates() {
        locationManager.stopUpdatingLocation()
    }
    
    /// Fetches QEPO data from MediaTek servers
    private func fetchMTKQEPOData() async throws -> MTKEphemerisData {
        // Try to download QEPO file (QG_R.DAT for GPS+GLONASS or QGPS.DAT for GPS-only)
        var lastError: Error?
        
        for server in mtkQEPOServers {
            do {
                guard let url = URL(string: server) else {
                    throw NSError(domain: "GPSController", code: 1, userInfo: [NSLocalizedDescriptionKey: "Invalid URL"])
                }
                
                let isGPSGLONASS = server.contains("QG_R.DAT")
                print("Attempting to download QEPO data (\(isGPSGLONASS ? "GPS+GLONASS" : "GPS-only")) from: \(server)")
                
                var request = URLRequest(url: url)
                request.timeoutInterval = 30
                request.cachePolicy = .reloadIgnoringLocalCacheData
                
                let (data, response) = try await URLSession.shared.data(for: request)
                
                guard let httpResponse = response as? HTTPURLResponse,
                      httpResponse.statusCode == 200 else {
                    throw NSError(domain: "GPSController", code: 2, userInfo: [NSLocalizedDescriptionKey: "Invalid response"])
                }
                
                // Verify QEPO data format (QEPO files are much smaller, typically 5-10KB)
                guard data.count > 1000,  // Minimum QEPO file size (around 5KB)
                      data.count < 50000,  // Maximum reasonable size (shouldn't exceed 50KB)
                      isValidQEPOData(data) else {
                    throw NSError(domain: "GPSController", code: 3, userInfo: [NSLocalizedDescriptionKey: "Invalid QEPO data format"])
                }
                
                print("Successfully downloaded QEPO data (\(isGPSGLONASS ? "GPS+GLONASS" : "GPS-only")): \(data.count) bytes")
                
                return MTKEphemerisData(
                    timestamp: Date(),
                    epoData: data,
                    validityHours: 6  // QEPO data is valid for 6 hours
                )
                
            } catch {
                lastError = error
                print("Failed to download from \(server): \(error)")
                continue
            }
        }
        
        throw lastError ?? NSError(domain: "GPSController", code: 4, userInfo: [NSLocalizedDescriptionKey: "All QEPO servers failed"])
    }
    
    /// Fetches AGPS data from Quectel's server (requires authentication)
    private func fetchQuectelAGPSData(username: String, password: String) async throws -> MTKEphemerisData {
        // Build URL with parameters
        var components = URLComponents(string: quectelAGPSServer)!
        components.queryItems = [
            URLQueryItem(name: "user", value: username),
            URLQueryItem(name: "pwd", value: password),
            URLQueryItem(name: "type", value: "full")  // Request full EPO data
        ]
        
        guard let url = components.url else {
            throw NSError(domain: "GPSController", code: 5, userInfo: [NSLocalizedDescriptionKey: "Invalid URL"])
        }
        
        let (data, response) = try await URLSession.shared.data(from: url)
        
        guard let httpResponse = response as? HTTPURLResponse,
              httpResponse.statusCode == 200 else {
            throw NSError(domain: "GPSController", code: 6, userInfo: [NSLocalizedDescriptionKey: "Authentication failed"])
        }
        
        return MTKEphemerisData(
            timestamp: Date(),
            epoData: data,
            validityHours: 168
        )
    }
    
    /// Validates QEPO data format
    private func isValidQEPOData(_ data: Data) -> Bool {
        // QEPO files are much smaller than regular EPO files:
        // - Unified QEPO contains ephemeris data for 6 hours
        // - QG_R.DAT: GPS + GLONASS (typically 8-12KB)
        // - QGPS.DAT: GPS only (typically 5-8KB)
        // Minimum reasonable size is around 1KB
        
        guard data.count >= 1000 else { return false }
        
        // QEPO files have a different structure than standard EPO
        // They're optimized for quick startup assistance
        // Basic validation: check size is reasonable for QEPO
        
        return data.count <= 50000  // QEPO should not exceed 50KB
    }
    
}

// MARK: - CLLocationManagerDelegate

extension GPSController: CLLocationManagerDelegate {
    
    func locationManagerDidChangeAuthorization(_ manager: CLLocationManager) {
        authorizationStatus = manager.authorizationStatus
        
        switch authorizationStatus {
        case .authorizedWhenInUse, .authorizedAlways:
            startLocationUpdates()
            break
        case .restricted, .denied:
            stopLocationUpdates()
            errorMessage = "Location access denied. GPS ephemeris data requires location access."
            break
        case .notDetermined:
            break
        @unknown default:
            break
        }
    }
    
    func locationManager(_ manager: CLLocationManager, didUpdateLocations locations: [CLLocation]) {
        guard let location = locations.last else { return }

        // Loose gate on purpose: per Quectel's AGNSS note the reference
        // position only needs to be within 30 km, so even a coarse indoor
        // WiFi fix is plenty. A strict (<50m) gate silently starved the
        // whole quick-start pipeline indoors.
        let locationAge = Date().timeIntervalSince(location.timestamp)
        if locationAge < 60.0 && location.horizontalAccuracy >= 0 && location.horizontalAccuracy < 500 {
            currentLocation = location

            // Download ephemeris if we've never succeeded (covers first run
            // AND a failed earlier attempt, e.g. no internet at launch)
            if (!hasAttemptedDownload || !isQEPODataValid()) && !isDownloadingEphemeris {
                print("Valid location received, downloading ephemeris data")
                downloadEphemerisData()
            }

            // If the drone connected before we had a location, the .ready
            // trigger already fired and gave up - retry now that we qualify
            checkAndTransmitEphemerisData()
        }
    }
    
    func locationManager(_ manager: CLLocationManager, didFailWithError error: Error) {
        errorMessage = "Location update failed: \(error.localizedDescription)"
    }
}

// MARK: - QEPO Data Extensions

extension GPSController {
    
    /// Provides information about the downloaded QEPO data
    func getEPOInfo() -> String? {
        guard let ephemeris = ephemerisData else { return nil }
        
        let formatter = DateFormatter()
        formatter.dateStyle = .medium
        formatter.timeStyle = .short
        
        return """
        QEPO Data Information:
        - Downloaded: \(formatter.string(from: ephemeris.timestamp))
        - Size: \(ephemeris.epoData.count) bytes
        - Valid for: \(ephemeris.validityHours) hours
        - Type: Unified QEPO (GPS + GLONASS)
        """
    }
    
    /// Checks if current QEPO data is still valid
    func isQEPODataValid() -> Bool {
        guard let ephemeris = ephemerisData else { return false }
        
        let hoursElapsed = Date().timeIntervalSince(ephemeris.timestamp) / 3600
        return hoursElapsed < Double(ephemeris.validityHours)
    }
    
    /// Checks if ephemeris data is available (regardless of validity)
    func hasEphemerisData() -> Bool {
        return ephemerisData != nil
    }
    
    /// Manually triggers ephemeris download (bypasses automatic download prevention)
    func forceDownloadEphemerisData() {
        downloadEphemerisData(force: true)
    }
    
    // MARK: - BLE Integration
    
    /// Sets up BLE controller observation for ephemeris data transmission
    func provideBLEController(_ controller: BLEController) {
        self.bleController = controller
        
        // Observe BLE connection state changes
        controller.$connectionState
            .sink { [weak self] state in
                self?.handleBLEStateChange(state)
            }
            .store(in: &cancellables)
    }
    
    /// Handles BLE connection state changes
    private func handleBLEStateChange(_ state: BLEConnectionState) {
        switch state {
        case .ready:
            // Connection is ready, check if we should transmit ephemeris data
            print("BLE connection ready, checking for ephemeris data transmission...")
            checkAndTransmitEphemerisData()
            
        case .disconnected:
            // Reset transmission flag for next connection
            hasTransmittedEphemeris = false
            setQEPOState(.undetermined)
            cancelQEPOConfirmationWatchdog()

        default:
            break
        }
    }
    
    /// Checks if ephemeris data should be transmitted and sends it
    /// Data structure sent via L2CAP:
    /// - [1 byte: BLELargeDataBlobType] (added by transmitLargeDataBlob)
    /// - [8 bytes: latitude as double]
    /// - [8 bytes: longitude as double]
    /// - [8 bytes: timestamp as double (seconds since 1970)]
    /// - [N bytes: QEPO data]
    private func checkAndTransmitEphemerisData() {
        guard let bleController = bleController,
              !hasTransmittedEphemeris,
              hasEphemerisData(),
              isQEPODataValid(),
              let epoData = getEPODataForL96(),
              let location = currentLocation else {
            // Don't transmit without a valid location
            if bleController != nil && !hasTransmittedEphemeris && hasEphemerisData() && isQEPODataValid() {
                print("Waiting for valid location before transmitting GPS ephemeris data...")
            }
            return
        }
        
        // Prepare the data packet using the header struct followed by QEPO data
        let latitude = location.coordinate.latitude
        let longitude = location.coordinate.longitude
        let timestamp: Double = Date().timeIntervalSince1970

        let header = GPSStartupFixHeader(
            latitude: latitude,
            longitude: longitude,
            timestamp: timestamp
        )
        var fullData = header.toData()
        fullData.append(epoData)
        
        print("Transmitting GPS ephemeris (QEPO) data to quadcopter...")
        print("Location: lat=\(latitude), lon=\(longitude)")
        print("Timestamp: \(timestamp) (\(Date()))")
        print(getEPOInfo() ?? "")
        print("Total payload: 24 bytes header + \(epoData.count) bytes QEPO = \(fullData.count) bytes")
        
        hasTransmittedEphemeris = true
        setQEPOState(.uploading)
        startQEPOConfirmationWatchdog()

        bleController.transmitLargeDataBlob(.GPSStartupFixData, fullData) { [weak self] error in
            if let error = error {
                print("Failed to transmit GPS ephemeris data: \(error)")
                // Reset flag on failure so we can retry
                self?.hasTransmittedEphemeris = false
                self?.setQEPOState(.failed)
                self?.cancelQEPOConfirmationWatchdog()
            } else {
                print("Successfully transmitted GPS ephemeris data to ESP32")
                // Keep the flag set - we've successfully sent it for this
                // connection. Stay in .uploading: the green check requires
                // the firmware's confirmation that the GPS module ACKed
                // every record (EPOUploadStatus telemetry).
            }
        }
    }

    // MARK: - QEPO state plumbing

    /// Called from telemetry when the firmware reports EPO upload progress.
    /// statusByte is EPOUploadTelemetryStatus from TelemetryEvent.h.
    func handleFirmwareEPOStatus(statusByte: UInt8, ackedRecords: UInt8, totalRecords: UInt8) {
        print("Firmware EPO status: \(statusByte) (\(ackedRecords)/\(totalRecords) records)")
        switch statusByte {
        case 1:  // Applying - drone is feeding records to the GPS module
            setQEPOState(.uploading)
        case 2:  // Succeeded - every record ACKed by the L96
            setQEPOState(.confirmed)
            cancelQEPOConfirmationWatchdog()
        case 3:  // Failed
            setQEPOState(.failed)
            cancelQEPOConfirmationWatchdog()
        default:
            break
        }
    }

    private func setQEPOState(_ state: QEPOState) {
        DispatchQueue.main.async {
            if self.qepoState != state {
                self.qepoState = state
            }
        }
    }

    /// If the firmware never confirms (or denies) the upload, fail the
    /// indicator rather than showing an eternal spinner
    private func startQEPOConfirmationWatchdog() {
        DispatchQueue.main.async {
            self.qepoConfirmationWatchdog?.invalidate()
            self.qepoConfirmationWatchdog = Timer.scheduledTimer(withTimeInterval: 30.0, repeats: false) { [weak self] _ in
                guard let self = self else { return }
                if self.qepoState == .uploading {
                    print("QEPO confirmation watchdog fired - no firmware verdict within 30s")
                    self.qepoState = .failed
                }
            }
        }
    }

    private func cancelQEPOConfirmationWatchdog() {
        DispatchQueue.main.async {
            self.qepoConfirmationWatchdog?.invalidate()
            self.qepoConfirmationWatchdog = nil
        }
    }
    
    /// Called when ephemeris download completes
    private func onEphemerisDownloadComplete() {
        // Check if we should immediately transmit
        if bleController?.connectionState == .ready {
            checkAndTransmitEphemerisData()
        }
    }
}

