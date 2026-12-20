// photo.swift -- one picture of the Vectrex's screen from a camera in front of it (macOS).
// docs/camera.md is the method; photo.sh runs this from Terminal, which is usually the app that
// has the camera's permission.
//
//   swiftc -O -o photo photo.swift
//   ./photo out.png "Camera name"        (any part of the name; with none, it lists them)
//
// It takes FRAMES frames (24), lets the exposure settle on the first ones and averages the last
// AVG (8): a stroke caught half drawn in one frame is whole in the average. FRAMES=1 AVG=1 is
// one exposure: what a picture that moves needs.
// GEOMETRY ONLY from these pictures: a CRT's brightness in a photo is phosphor and exposure,
// not data.
//
// It never leaves the camera held: the session is stopped on every way out, and STOP seconds
// (25) end it even if no frame ever arrives.
import AVFoundation
import CoreImage
import Foundation
import ImageIO
import UniformTypeIdentifiers

let args = CommandLine.arguments
let outPath = args.count > 1 ? args[1] : "screen.png"
let want = args.count > 2 ? args[2] : ""
let env = ProcessInfo.processInfo.environment
let frames = Int(env["FRAMES"] ?? "") ?? 24
let avgN = Int(env["AVG"] ?? "") ?? 8
let stopAfter = Double(env["STOP"] ?? "") ?? 25

func fail(_ msg: String) -> Never {
    FileHandle.standardError.write(("photo: " + msg + "\n").data(using: .utf8)!)
    exit(1)
}

let discovery = AVCaptureDevice.DiscoverySession(
    deviceTypes: [.external, .builtInWideAngleCamera, .continuityCamera],
    mediaType: .video, position: .unspecified)
guard let device = discovery.devices.first(where: { !want.isEmpty && $0.localizedName.contains(want) }) else {
    let names = discovery.devices.map { $0.localizedName }.joined(separator: ", ")
    fail((want.isEmpty ? "which camera?" : "no camera named \(want)") + " (there are: \(names))")
}

final class Grabber: NSObject, AVCaptureVideoDataOutputSampleBufferDelegate {
    var count = 0
    var acc: [Float] = []
    var accN = 0
    var w = 0, h = 0
    let done = DispatchSemaphore(value: 0)

    func captureOutput(_ output: AVCaptureOutput, didOutput sb: CMSampleBuffer, from c: AVCaptureConnection) {
        count += 1
        if count > frames { return }
        if count <= frames - avgN { if count == frames { done.signal() }; return }
        guard let pb = CMSampleBufferGetImageBuffer(sb) else { return }
        CVPixelBufferLockBaseAddress(pb, .readOnly)
        defer { CVPixelBufferUnlockBaseAddress(pb, .readOnly) }
        let width = CVPixelBufferGetWidth(pb), height = CVPixelBufferGetHeight(pb)
        let stride = CVPixelBufferGetBytesPerRow(pb)
        guard let base = CVPixelBufferGetBaseAddress(pb)?.assumingMemoryBound(to: UInt8.self) else { return }
        if acc.isEmpty { w = width; h = height; acc = [Float](repeating: 0, count: w * h * 4) }
        if width != w || height != h { return }
        for y in 0..<h {
            let row = base + y * stride
            for x in 0..<w {
                let i = (y * w + x) * 4
                acc[i] += Float(row[x * 4]); acc[i + 1] += Float(row[x * 4 + 1])
                acc[i + 2] += Float(row[x * 4 + 2]); acc[i + 3] += Float(row[x * 4 + 3])
            }
        }
        accN += 1
        if count == frames { done.signal() }
    }
}

let session = AVCaptureSession()
session.sessionPreset = .high
if session.canSetSessionPreset(.photo) { session.sessionPreset = .photo }
guard let input = try? AVCaptureDeviceInput(device: device), session.canAddInput(input) else {
    fail("cannot open \(device.localizedName) (camera permission for this terminal?)")
}
session.addInput(input)
let output = AVCaptureVideoDataOutput()
output.videoSettings = [kCVPixelBufferPixelFormatTypeKey as String: kCVPixelFormatType_32BGRA]
output.alwaysDiscardsLateVideoFrames = true
let grabber = Grabber()
let queue = DispatchQueue(label: "photo")
output.setSampleBufferDelegate(grabber, queue: queue)
guard session.canAddOutput(output) else { fail("cannot add a video output") }
session.addOutput(output)

session.startRunning()
let got = grabber.done.wait(timeout: .now() + stopAfter)
session.stopRunning()
if got == .timedOut || grabber.accN == 0 {
    fail("no picture from \(device.localizedName) in \(Int(stopAfter)) s (\(grabber.count) frames)")
}

// the average, BGRA -> an RGB PNG
let w = grabber.w, h = grabber.h, n = Float(grabber.accN)
var px = [UInt8](repeating: 0, count: w * h * 4)
for i in 0..<(w * h) {
    px[i * 4] = UInt8(min(255, grabber.acc[i * 4 + 2] / n))
    px[i * 4 + 1] = UInt8(min(255, grabber.acc[i * 4 + 1] / n))
    px[i * 4 + 2] = UInt8(min(255, grabber.acc[i * 4] / n))
    px[i * 4 + 3] = 255
}
let cs = CGColorSpaceCreateDeviceRGB()
guard let ctx = CGContext(data: &px, width: w, height: h, bitsPerComponent: 8, bytesPerRow: w * 4,
                          space: cs, bitmapInfo: CGImageAlphaInfo.noneSkipLast.rawValue),
      let img = ctx.makeImage(),
      let dest = CGImageDestinationCreateWithURL(URL(fileURLWithPath: outPath) as CFURL,
                                                 UTType.png.identifier as CFString, 1, nil) else {
    fail("cannot write \(outPath)")
}
CGImageDestinationAddImage(dest, img, nil)
guard CGImageDestinationFinalize(dest) else { fail("cannot write \(outPath)") }
print("\(outPath)  \(w)x\(h), \(grabber.accN) frames averaged")
