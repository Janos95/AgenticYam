// scene MODEL PATH: keep PATH fresh with images from the iPhone with this model ID.
// Runs beside the servo loop. Each image replaces the last one atomically. The file's modification
// time is the capture time, which agreed with the wrist camera's within about 20 ms.
#import <AVFoundation/AVFoundation.h>
#import <CoreImage/CoreImage.h>
#import <fcntl.h>
#import <sys/stat.h>

@interface Sink : NSObject <AVCaptureVideoDataOutputSampleBufferDelegate>
@property(strong) CIContext *context;
@property(strong) NSString *path;
@property double first;
@end

@implementation Sink
- (void)captureOutput:(AVCaptureOutput *)output
    didOutputSampleBuffer:(CMSampleBufferRef)sample
           fromConnection:(AVCaptureConnection *)connection {
    @autoreleasepool {
        double now = NSProcessInfo.processInfo.systemUptime;
        CVPixelBufferRef pb = CMSampleBufferGetImageBuffer(sample);
        if (!self.first)
            self.first = now;
        if (!pb || now - self.first < 2) // Let exposure and focus settle.
            return;
        double pts = CMTimeGetSeconds(CMSampleBufferGetPresentationTimeStamp(sample));
        double age = CMTimeGetSeconds(CMClockGetTime(CMClockGetHostTimeClock())) - pts;
        double taken = NSDate.date.timeIntervalSince1970 - age;
        CIImage *im = [CIImage imageWithCVPixelBuffer:pb];
        CGColorSpaceRef cs = CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
        NSData *jpeg = [self.context JPEGRepresentationOfImage:im colorSpace:cs options:@{}];
        CGColorSpaceRelease(cs);
        NSString *draft = [self.path stringByAppendingString:@".tmp"];
        struct timespec at = {(time_t)taken, (long)((taken - floor(taken)) * 1e9)};
        struct timespec times[2] = {at, at};
        if (!jpeg.length || ![jpeg writeToFile:draft atomically:NO] ||
            utimensat(AT_FDCWD, draft.UTF8String, times, 0) ||
            rename(draft.UTF8String, self.path.UTF8String))
            exit(1);
    }
}
@end

int main(int argc, char **argv) {
    @autoreleasepool {
        if (argc != 3)
            return 2;
        AVCaptureDevice *cam = nil;
        for (AVCaptureDevice *dev in [AVCaptureDevice devicesWithMediaType:AVMediaTypeVideo]) {
            if (!dev.isContinuityCamera || ![dev.modelID isEqualToString:@(argv[1])])
                continue;
            if (cam) {
                fprintf(stderr, "Two phones with model %s\n", argv[1]);
                return 1;
            }
            cam = dev;
        }
        NSError *err = nil;
        AVCaptureDeviceInput *input =
            cam ? [AVCaptureDeviceInput deviceInputWithDevice:cam error:&err] : nil;
        AVCaptureSession *session = [AVCaptureSession new];
        AVCaptureVideoDataOutput *output = [AVCaptureVideoDataOutput new];
        output.alwaysDiscardsLateVideoFrames = YES;
        if (!input || ![session canAddInput:input] || ![session canAddOutput:output]) {
            fprintf(stderr, "Phone %s: %s\n", argv[1],
                    err ? err.localizedDescription.UTF8String : "not available");
            return 1;
        }
        Sink *sink = [Sink new];
        sink.path = @(argv[2]);
        sink.context = [CIContext contextWithOptions:@{kCIContextCacheIntermediates : @NO}];
        [output setSampleBufferDelegate:sink
                                  queue:dispatch_queue_create("scene", DISPATCH_QUEUE_SERIAL)];
        [session addInput:input];
        [session addOutput:output];
        [session startRunning];
        [[NSRunLoop currentRunLoop] run];
    }
    return 0;
}
