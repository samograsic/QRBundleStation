# DTN QRBundle: Paper-Based Bundle Transport

A demonstration project showcasing the universality of DTN (Delay-Tolerant Networking) architecture by transmitting Bundle Protocol v7 (BPv7) bundles through printed QR codes on paper that can be scanned and processed by ION DTN nodes.

## Project Overview

This project demonstrates an edge-case scenario of DTN networking where bundles are:
1. **Generated** by an Adafruit Feather M0 microcontroller
2. **Encoded** as CBOR (RFC 8949) following Bundle Protocol v7 specification
3. **Printed** as QR codes on thermal paper using a 58mm thermal printer
4. **Scanned** using a standard 2D barcode scanner connected via USB
5. **Processed** by ION DTN software through a UART Convergence Layer

This implementation showcases the flexibility and universality of the DTN architecture, proving that bundles can be transported through virtually any medium - even paper!

## Hardware Components

- **Adafruit Feather M0** - Microcontroller development board
- **58mm Thermal Printer** - Connected via serial (19200 baud)
- **2D Barcode Scanner** - USB-connected scanner for reading QR codes
- **Raspberry Pi** - Running ION DTN node with UART convergence layer

## Software Architecture

### Bundle Generation (Arduino)
- Creates valid BPv7 bundles with CBOR encoding
- Uses CRC-16 checksums for block integrity
- Supports IPN (Internet Protocol Numbers) endpoint addressing
- Includes creation timestamp and lifetime management
- No dynamic memory allocation (static buffers only)

### Key Features
- **Static Memory Management**: No malloc/free operations for embedded reliability
- **CBOR Encoding**: Uses TinyCBOR library for RFC 8949 compliance
- **QR Code Generation**: Automatic version selection based on bundle size
- **Print Optimization**: Banded printing for thermal printer compatibility
- **Logo Integration**: Custom IPNSIG logo printed with each bundle

## Bundle Structure

The generated bundles follow BPv7 specification with:
- **Primary Block**: Source/destination EIDs, timestamps, lifetime
- **Payload Block**: User message data
- **CRC Protection**: 16-bit CRC on each block for integrity

Example bundle contains the message: "Welcome to the IPNSIG from the QR world!"

## Project Photos

### 1. Bundle Generation and Printing
![Printed QR Bundle](printedbundle.jpeg)
*QR code containing a complete BPv7 bundle printed on thermal paper with IPNSIG logo header*

### 2. Bundle Scanning Process
![Scanning Process](scanning.jpeg)  
*2D barcode scanner reading the printed QR bundle - bridge between paper and digital DTN*

### 3. ION Node Reception
![ION Receiving Bundle](ionreceive.jpeg)
*ION DTN node successfully receiving and processing the scanned bundle via UART convergence layer, displayed in bpsink application*

## Technical Specifications

- **QR Version**: Auto-selected (1-25) based on bundle size
- **Error Correction**: ECC Low for maximum data capacity
- **Print Scale**: 7x scaling for reliable scanning
- **Max Bundle Size**: 260 bytes (QR capacity constraint)
- **Printer Width**: 384 pixels (58mm thermal paper)
- **Bundle Protocol**: BPv7 with CBOR encoding

## Build Instructions

1. Install required Arduino libraries:
   - Adafruit_Thermal
   - qrcode
   - tinycbor

2. Connect hardware:
   - Thermal printer to Feather M0 Serial1 (19200 baud)
   - Power both devices appropriately

3. Upload `QRBundle.ino` to Feather M0

4. Configure ION node with UART convergence layer

5. Connect 2D scanner to ION system via USB

## Use Cases

- **Offline Bundle Storage**: Long-term paper-based bundle archival
- **Air-Gapped Networks**: Manual bundle transfer between isolated systems  
- **Educational Demonstrations**: Visual representation of DTN bundle structure
- **Emergency Communications**: Paper-based backup when electronic systems fail
- **Research Applications**: Novel transport layer experimentation

## Educational Value

This project demonstrates:
- **DTN Protocol Stack**: Bundle Protocol v7 implementation details
- **CBOR Encoding**: Structured data serialization in space-constrained environments
- **Convergence Layers**: How DTN adapts to different transport mechanisms
- **Embedded Programming**: Resource-constrained microcontroller development
- **Cross-Platform Integration**: Bridging embedded systems with DTN infrastructure

## Future Enhancements

- Support for larger bundles using QR code sequences
- Bundle fragmentation and reassembly for oversized messages
- Digital signature integration for authentication
- Batch processing of multiple bundles per print job
- Integration with other DTN routing protocols

## License

This project demonstrates DTN concepts for educational purposes and research applications.

---

*This project showcases the true universality of DTN architecture - if it can carry data, DTN can route through it, even paper!*