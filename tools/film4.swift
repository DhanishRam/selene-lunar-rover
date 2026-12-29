// macOS video sink for film4.py. No audio track or external libraries.
import AVFoundation
import AppKit
import Foundation

func check(_ result: Bool, _ message: String) {
    if !result { fputs(message + "\n", stderr); exit(1) }
}

let args = CommandLine.arguments
let file = URL(fileURLWithPath: args[1])
let width = 1280, height = 720
let fps: Int32 = 24
if args[2] == "inspect" {
    let asset = AVURLAsset(url: file)
    let tracks = asset.tracks(withMediaType: .video)
    check(tracks.count == 1 && asset.tracks(withMediaType: .audio).isEmpty, "Expected one silent movie")
    let codec = CMFormatDescriptionGetMediaSubType(tracks[0].formatDescriptions.first as! CMFormatDescription)
    check(codec == kCMVideoCodecType_H264, "Expected H.264")
    print("H.264", tracks[0].naturalSize, tracks[0].nominalFrameRate, asset.duration.seconds)
    let frames = AVAssetImageGenerator(asset: asset)
    frames.requestedTimeToleranceBefore = .zero
    frames.requestedTimeToleranceAfter = .zero
    for s in args.dropFirst(3) {
        let frame = try frames.copyCGImage(at: CMTime(seconds: Double(s)!, preferredTimescale: fps), actualTime: nil)
        let bitmap = NSBitmapImageRep(cgImage: frame)
        try bitmap.representation(using: .png, properties: [:])!.write(to: file.deletingLastPathComponent().appendingPathComponent("frame-"+s+".png"))
    }
    exit(0)
}

let writer = try AVAssetWriter(outputURL: file, fileType: .mp4)
let settings: [String: Any] = [
    AVVideoCodecKey: AVVideoCodecType.h264, AVVideoWidthKey: width, AVVideoHeightKey: height,
    AVVideoCompressionPropertiesKey: [
        AVVideoAverageBitRateKey: 840000, AVVideoMaxKeyFrameIntervalKey: 72,
        AVVideoExpectedSourceFrameRateKey: fps, AVVideoProfileLevelKey: AVVideoProfileLevelH264HighAutoLevel
    ] as [String: Any]
]
let input = AVAssetWriterInput(mediaType: .video, outputSettings: settings)
input.expectsMediaDataInRealTime = false
let attrs = [kCVPixelBufferPixelFormatTypeKey as String: Int(kCVPixelFormatType_32BGRA),
             kCVPixelBufferWidthKey as String: width, kCVPixelBufferHeightKey as String: height]
let adapter = AVAssetWriterInputPixelBufferAdaptor(assetWriterInput: input, sourcePixelBufferAttributes: attrs)
writer.add(input)
check(writer.startWriting(), writer.error?.localizedDescription ?? "Cannot start writer")
writer.startSession(atSourceTime: .zero)
let count = Int(args[2])!
for i in 0..<count {
    autoreleasepool {
        while !input.isReadyForMoreMediaData {
            check(writer.status == .writing, writer.error?.localizedDescription ?? "Video encoder failed")
            usleep(1000)
        }
        var buffer: CVPixelBuffer?
        check(CVPixelBufferPoolCreatePixelBuffer(nil, adapter.pixelBufferPool!, &buffer) == kCVReturnSuccess, "No buffer")
        let pixel = buffer!
        CVPixelBufferLockBaseAddress(pixel, [])
        let base = CVPixelBufferGetBaseAddress(pixel)!
        let stride = CVPixelBufferGetBytesPerRow(pixel)
        check(stride == width * 4, "Unexpected pixel stride")
        check(fread(base, 1, stride*height, stdin) == stride*height, "Truncated input")
        CVPixelBufferUnlockBaseAddress(pixel, [])
        let ok = adapter.append(pixel, withPresentationTime: CMTime(value: Int64(i), timescale: fps))
        check(ok, writer.error?.localizedDescription ?? "Encoding failed")
    }
}
input.markAsFinished()
writer.endSession(atSourceTime: CMTime(value: Int64(count), timescale: fps))
let done = DispatchSemaphore(value: 0)
writer.finishWriting { done.signal() }
done.wait()
check(writer.status == .completed, writer.error?.localizedDescription ?? "Incomplete file")
