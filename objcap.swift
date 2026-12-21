import Foundation
import RealityKit

// objcap <images-dir> <out.usdz> <obj-dir> <detail: preview|reduced|medium|full> [--no-mask]
let args = CommandLine.arguments
guard args.count >= 5 else {
    FileHandle.standardError.write("usage: objcap IMAGES OUT.usdz OBJDIR DETAIL [--no-mask]\n".data(using: .utf8)!)
    exit(2)
}
guard PhotogrammetrySession.isSupported else {
    FileHandle.standardError.write("Object Capture is not supported on this Mac\n".data(using: .utf8)!)
    exit(3)
}

let details: [String: PhotogrammetrySession.Request.Detail] = [
    "preview": .preview, "reduced": .reduced, "medium": .medium, "full": .full,
]
let detail = details[args[4]] ?? .medium

var config = PhotogrammetrySession.Configuration()
config.sampleOrdering = args.contains("--unordered") ? .unordered : .sequential
config.featureSensitivity = args.contains("--normal") ? .normal : .high
config.isObjectMaskingEnabled = !args.contains("--no-mask")

let session: PhotogrammetrySession
do {
    session = try PhotogrammetrySession(input: URL(fileURLWithPath: args[1], isDirectory: true), configuration: config)
} catch {
    FileHandle.standardError.write("could not start session: \(error)\n".data(using: .utf8)!)
    exit(4)
}

let usdz = URL(fileURLWithPath: args[2])
let objDir = URL(fileURLWithPath: args[3], isDirectory: true)
try? FileManager.default.createDirectory(at: objDir, withIntermediateDirectories: true)

var failed = false
Task {
    do {
        for try await output in session.outputs {
            switch output {
            case .requestProgress(_, let fraction):
                print(String(format: "progress %.0f", fraction * 100))
                fflush(stdout)
            case .requestError(_, let error):
                FileHandle.standardError.write("request failed: \(error)\n".data(using: .utf8)!)
                failed = true
            case .invalidSample(let id, let reason):
                print("skipped sample \(id): \(reason)")
            case .processingComplete:
                exit(failed ? 1 : 0)
            default:
                break
            }
        }
    } catch {
        FileHandle.standardError.write("session error: \(error)\n".data(using: .utf8)!)
        exit(1)
    }
}

do {
    try session.process(requests: [
        .modelFile(url: usdz, detail: detail),
        .modelFile(url: objDir, detail: detail),
    ])
} catch {
    FileHandle.standardError.write("process failed: \(error)\n".data(using: .utf8)!)
    exit(1)
}
RunLoop.main.run()
