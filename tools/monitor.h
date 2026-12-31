#import <Cocoa/Cocoa.h>
// Read-only panel views. Neither the camera nor history viewer controls the robot.
#import <AVFoundation/AVFoundation.h>
#import <QuartzCore/QuartzCore.h>

static NSView *surface(NSView *parent, NSRect rect, CGFloat radius) {
    NSView *v = [[NSView alloc] initWithFrame:rect];
    v.wantsLayer = YES;
    v.layer.cornerRadius = radius;
    v.layer.masksToBounds = YES;
    v.layer.backgroundColor = [NSColor colorWithWhite:.10 alpha:1].CGColor;
    [parent addSubview:v];
    return v;
}

static AVCaptureDevice *findCamera(void) {
    AVCaptureDevice *camera = nil;
    for (AVCaptureDevice *dev in [AVCaptureDevice devicesWithMediaType:AVMediaTypeVideo]) {
        if (![dev.localizedName isEqualToString:@"HD USB Camera"] ||
            ![dev.uniqueID.lowercaseString hasSuffix:@"32e49230"])
            continue;
        if (camera)
            return nil; // Two of them: do not guess.
        camera = dev;
    }
    return camera;
}

// Looks for the camera every second, so it comes back after being unplugged.
static AVCaptureVideoPreviewLayer *shown; // The live wrist view. Main thread only.

static void startPreview(NSView *view) {
    static dispatch_source_t timer;
    static AVCaptureDevice *camera;
    static AVCaptureSession *session;
    dispatch_queue_t queue = dispatch_queue_create("yam.preview", DISPATCH_QUEUE_SERIAL);
    timer = dispatch_source_create(DISPATCH_SOURCE_TYPE_TIMER, 0, 0, queue);
    dispatch_source_set_timer(timer, DISPATCH_TIME_NOW, NSEC_PER_SEC, 100 * NSEC_PER_MSEC);
    dispatch_source_set_event_handler(timer, ^{
      @autoreleasepool {
          if (camera.connected && session.running)
              return;
          [session stopRunning];
          session = nil;
          camera = findCamera();
          AVCaptureDeviceInput *input =
              camera ? [AVCaptureDeviceInput deviceInputWithDevice:camera error:NULL] : nil;
          AVCaptureSession *next = [AVCaptureSession new];
          BOOL usable = input && [next canAddInput:input];
          if (usable) {
              [next addInput:input];
              if ([next canSetSessionPreset:AVCaptureSessionPreset1920x1080])
                  next.sessionPreset = AVCaptureSessionPreset1920x1080;
              session = next;
          }
          dispatch_async(dispatch_get_main_queue(), ^{
            [shown removeFromSuperlayer];
            shown = nil;
            if (!usable)
                return;
            shown = [AVCaptureVideoPreviewLayer layerWithSession:next];
            shown.frame = view.bounds;
            shown.videoGravity = AVLayerVideoGravityResizeAspect;
            shown.connection.automaticallyAdjustsVideoMirroring = NO;
            if (shown.connection.isVideoMirroringSupported)
                shown.connection.videoMirrored = NO;
            [shown setAffineTransform:CGAffineTransformMakeRotation(M_PI)];
            [view.layer addSublayer:shown];
          });
          [session startRunning];
      }
    });
    dispatch_resume(timer);
}

@interface Observation : NSButton
@property(strong) NSImage *wide, *phone; // Everything the model was sent for this step.
@property(strong) NSTextField *caption;
@property(copy) NSString *text; // The action, with any angles on a second line.
@property(strong) NSImageView *thumb, *phoneThumb;
@property(strong) NSPanel *viewer;
@end
@implementation Observation
- (BOOL)acceptsFirstMouse:(NSEvent *)event {
    return YES;
}
- (instancetype)initWithFrame:(NSRect)rect {
    if ((self = [super initWithFrame:rect])) {
        self.title = @"";
        self.bordered = NO;
        self.thumb = [self photo:nil frame:NSMakeRect(0, 22, 122, 69) radius:8];
        self.phoneThumb = [self photo:nil frame:NSZeroRect radius:8];
        [self addSubview:self.thumb];
        [self addSubview:self.phoneThumb];
        self.caption = [NSTextField labelWithString:@""];
        self.caption.frame = NSMakeRect(0, 0, rect.size.width, 16);
        self.caption.font = [NSFont monospacedSystemFontOfSize:11 weight:NSFontWeightMedium];
        self.caption.alignment = NSTextAlignmentCenter;
        self.caption.lineBreakMode = NSLineBreakByTruncatingTail;
        self.caption.maximumNumberOfLines = 1;
        [self addSubview:self.caption];
        [self setAccessibilityLabel:@"Observation"];
    }
    return self;
}
- (NSImageView *)photo:(NSImage *)image frame:(NSRect)frame radius:(CGFloat)radius {
    NSImageView *v = [[NSImageView alloc] initWithFrame:frame];
    v.image = image;
    v.imageScaling = NSImageScaleProportionallyUpOrDown;
    v.wantsLayer = YES;
    v.layer.cornerRadius = radius;
    v.layer.masksToBounds = YES;
    v.layer.backgroundColor = [NSColor colorWithWhite:.13 alpha:1].CGColor;
    return v;
}
// Buttons count y from the top. With two cameras a step is one card: the action as its title,
// then the wrist and phone images joined edge to edge.
- (void)arrange {
    BOOL two = self.bounds.size.width > 200;
    NSString *text = self.text ?: @"";
    self.wantsLayer = YES;
    self.layer.cornerRadius = 11;
    self.layer.backgroundColor = two ? [NSColor colorWithWhite:.17 alpha:1].CGColor : NULL;
    self.phoneThumb.hidden = !two;
    self.thumb.layer.maskedCorners = two ? kCALayerMinXMinYCorner | kCALayerMinXMaxYCorner
                                         : kCALayerMinXMinYCorner | kCALayerMinXMaxYCorner |
                                               kCALayerMaxXMinYCorner | kCALayerMaxXMaxYCorner;
    self.phoneThumb.layer.maskedCorners = kCALayerMaxXMinYCorner | kCALayerMaxXMaxYCorner;
    if (two) {
        self.caption.stringValue = [text stringByReplacingOccurrencesOfString:@"\n" withString:@"  "];
        self.caption.maximumNumberOfLines = 1;
        self.caption.frame = NSMakeRect(6, 6, 236, 16);
        self.thumb.frame = NSMakeRect(6, 26, 117, 66);
        self.phoneThumb.frame = NSMakeRect(125, 26, 117, 66);
    } else {
        BOOL pose = [text containsString:@"\n"];
        self.caption.stringValue = text;
        self.caption.maximumNumberOfLines = pose ? 2 : 1;
        self.caption.frame = NSMakeRect(0, 0, 122, pose ? 29 : 16);
        self.thumb.frame = NSMakeRect(0, pose ? 31 : 22, 122, pose ? 60 : 69);
    }
}
- (NSView *)hitTest:(NSPoint)point {
    return [super hitTest:point] ? self : nil;
}
- (void)showImages:(NSArray<NSImage *> *)images {
    if (!images.count)
        return;
    NSRect parent = self.window.frame, screen = self.window.screen.visibleFrame;
    CGFloat left = NSMinX(parent) - NSMinX(screen), right = NSMaxX(screen) - NSMaxX(parent);
    CGFloat gap = 8, room = (screen.size.height - 12 - gap * (images.count - 1)) / images.count;
    CGFloat width = MIN(MIN(800, MAX(left, right) - 20), room * 16 / 9), each = width * 9 / 16;
    if (width < 100)
        return;
    CGFloat height = each * images.count + gap * (images.count - 1);
    CGFloat x = left > right ? NSMinX(parent) - width - 8 : NSMaxX(parent) + 8;
    CGFloat y = MAX(NSMinY(screen) + 4, MIN(NSMaxY(screen) - height - 4, NSMaxY(parent) - height));
    if (!self.viewer) {
        self.viewer = [[NSPanel alloc]
            initWithContentRect:NSMakeRect(x, y, width, height)
                      styleMask:NSWindowStyleMaskBorderless | NSWindowStyleMaskNonactivatingPanel
                        backing:NSBackingStoreBuffered
                          defer:NO];
        self.viewer.ignoresMouseEvents = YES;
        self.viewer.hidesOnDeactivate = NO;
        self.viewer.opaque = NO;
        self.viewer.hasShadow = YES;
        self.viewer.level = NSFloatingWindowLevel;
        self.viewer.backgroundColor = NSColor.clearColor;
        [self.window addChildWindow:self.viewer ordered:NSWindowAbove];
    }
    [self.viewer setFrame:NSMakeRect(x, y, width, height) display:NO];
    NSView *stack = [[NSView alloc] initWithFrame:NSMakeRect(0, 0, width, height)];
    for (NSUInteger i = 0; i < images.count; i++) {
        NSRect frame = NSMakeRect(0, height - each - i * (each + gap), width, each);
        [stack addSubview:[self photo:images[i] frame:frame radius:12]];
    }
    self.viewer.contentView = stack;
    [self.viewer orderFrontRegardless];
}
- (void)mouseDown:(NSEvent *)event {
    NSMutableArray *images = [NSMutableArray array];
    if (self.wide)
        [images addObject:self.wide];
    if (self.phone)
        [images addObject:self.phone];
    [self showImages:images];
}
- (void)mouseUp:(NSEvent *)event {
    [self.viewer orderOut:nil];
}
@end

static NSArray *readPhotos(void) {
    NSString *source = [NSString stringWithContentsOfFile:@"source"
                                                 encoding:NSUTF8StringEncoding
                                                    error:NULL];
    if (![source hasPrefix:@"live-"] || [source containsString:@"/"])
        return @[];
    NSString *base = [@".." stringByAppendingPathComponent:source];
    NSString *path = [base stringByAppendingPathComponent:@"history.json"];
    NSData *data = [NSData dataWithContentsOfFile:path];
    static NSData *previous;
    if ([data isEqual:previous])
        return nil;
    previous = data;
    if (!data || data.length > 8192)
        return @[];
    NSArray *entries = [NSJSONSerialization JSONObjectWithData:data options:0 error:NULL];
    if (![entries isKindOfClass:NSArray.class] || entries.count > 3)
        return @[];
    NSMutableArray *result = [NSMutableArray array];
    for (NSDictionary *entry in entries) {
        if (![entry isKindOfClass:NSDictionary.class])
            continue;
        NSString *key = entry[@"id"];
        NSArray *cmd = entry[@"cmd"];
        if (![key isKindOfClass:NSString.class] || key.length != 32 || [key containsString:@"/"] ||
            ![cmd isKindOfClass:NSArray.class] || !cmd.count || cmd.count > 7)
            continue;
        BOOL valid = YES;
        for (id arg in cmd)
            if (![arg isKindOfClass:NSString.class])
                valid = NO;
        if (!valid)
            continue;
        NSString *name = [cmd componentsJoinedByString:@" "];
        if (cmd.count == 7) {
            NSString *xyz = [[cmd subarrayWithRange:NSMakeRange(0, 4)] componentsJoinedByString:@" "];
            NSString *rpy = [[cmd subarrayWithRange:NSMakeRange(4, 3)] componentsJoinedByString:@"° "];
            name = [NSString stringWithFormat:@"%@\n%@°", xyz, rpy];
        }
        NSString *stem = [base stringByAppendingPathComponent:key];
        NSString *state = entry[@"state"];
        BOOL pending = [state isEqual:@"pending"];
        NSImage *wide =
            pending
                ? nil
                : [[NSImage alloc] initWithContentsOfFile:[stem stringByAppendingString:@"-view.jpg"]];
        // Written by the model's tool once the phone image has gone out with the reply.
        NSString *scene = entry[@"scene"];
        BOOL named = [scene isKindOfClass:NSString.class] && [scene hasPrefix:@"scene-"] &&
                     ![scene containsString:@"/"];
        NSImage *phone = named ? [[NSImage alloc]
                                     initWithContentsOfFile:[base stringByAppendingPathComponent:scene]]
                               : nil;
        [result addObject:@{
            @"phone" : phone ?: NSNull.null,
            @"label" : name,
            @"pending" : @(pending),
            @"rejected" : @([state isEqual:@"rejected"]),
            @"wide" : wide ?: NSNull.null
        }];
    }
    return result;
}

static void watchPhotos(NSArray<Observation *> *tiles) {
    dispatch_queue_t queue = dispatch_queue_create("yam.history", DISPATCH_QUEUE_SERIAL);
    static dispatch_source_t timer;
    timer = dispatch_source_create(DISPATCH_SOURCE_TYPE_TIMER, 0, 0, queue);
    dispatch_source_set_timer(timer, DISPATCH_TIME_NOW, 150 * NSEC_PER_MSEC, 25 * NSEC_PER_MSEC);
    dispatch_source_set_event_handler(timer, ^{
      @autoreleasepool {
          NSArray *rows = readPhotos();
          if (!rows)
              return;
          dispatch_async(dispatch_get_main_queue(), ^{
            for (NSUInteger i = 0; i < tiles.count; i++) {
                Observation *t = tiles[i];
                NSDictionary *r = i < rows.count ? rows[i] : nil;
                t.wide = r[@"wide"] == NSNull.null ? nil : r[@"wide"];
                t.phone = r[@"phone"] == NSNull.null ? nil : r[@"phone"];
                t.phoneThumb.image = t.phone;
                t.thumb.image = t.wide
                                    ?: ([r[@"pending"] boolValue]
                                            ? [NSImage imageWithSystemSymbolName:@"ellipsis"
                                                        accessibilityDescription:@"In progress"]
                                            : nil);
                t.text = r[@"label"];
                [t arrange];
                t.caption.textColor =
                    [r[@"rejected"] boolValue]
                        ? NSColor.systemRedColor
                        : ([r[@"pending"] boolValue] ? NSColor.systemOrangeColor : NSColor.whiteColor);
                t.toolTip = t.text;
            }
          });
      }
    });
    dispatch_resume(timer);
}

// The phone's live view, from the images its capture process writes for the current run.
static void watchPhone(NSView *view, void (^layout)(BOOL twoCameras)) {
    dispatch_queue_t queue = dispatch_queue_create("yam.phone", DISPATCH_QUEUE_SERIAL);
    static dispatch_source_t timer;
    static BOOL two;
    timer = dispatch_source_create(DISPATCH_SOURCE_TYPE_TIMER, 0, 0, queue);
    dispatch_source_set_timer(timer, DISPATCH_TIME_NOW, 80 * NSEC_PER_MSEC, 10 * NSEC_PER_MSEC);
    dispatch_source_set_event_handler(timer, ^{
      @autoreleasepool {
          NSString *run = [NSString stringWithContentsOfFile:@"source"
                                                    encoding:NSUTF8StringEncoding
                                                       error:NULL];
          if (![run hasPrefix:@"live-"] || [run containsString:@"/"])
              return;
          NSString *path = [NSString stringWithFormat:@"../%@/scene.jpg", run];
          NSDate *taken = [NSFileManager.defaultManager attributesOfItemAtPath:path
                                                                         error:NULL].fileModificationDate;
          // An old image must not pass for a live one. Black means the phone is off.
          CGImageRef image = NULL;
          if (taken && -taken.timeIntervalSinceNow < 2) {
              CGImageSourceRef file = CGImageSourceCreateWithURL(
                  (__bridge CFURLRef)[NSURL fileURLWithPath:path], NULL);
              if (file) {
                  image = CGImageSourceCreateThumbnailAtIndex(file, 0, (__bridge CFDictionaryRef) @{
                      (id)kCGImageSourceCreateThumbnailFromImageAlways : @YES,
                      (id)kCGImageSourceThumbnailMaxPixelSize : @800
                  });
                  CFRelease(file);
              }
          }
          id contents = CFBridgingRelease(image);
          dispatch_async(dispatch_get_main_queue(), ^{
            if (two != (taken != nil)) {
                two = taken != nil;
                layout(two);
            }
            [CATransaction begin];
            CATransaction.disableActions = YES;
            view.layer.contentsGravity = kCAGravityResizeAspect;
            view.layer.contents = contents;
            [CATransaction commit];
          });
      }
    });
    dispatch_resume(timer);
}
