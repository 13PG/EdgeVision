#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>

#include <mpp_buffer.h>
#include <mpp_frame.h>
#include <mpp_packet.h>
#include <rk_mpi.h>
#include <rk_venc_cfg.h>

enum { width = 640, height = 480, frame_bytes = width * height * 3 / 2 };

static bool check_mpp(MPP_RET code, const char *operation)
{
    if (code == MPP_OK)
        return true;
    fprintf(stderr, "MPP %s failed (%d)\n", operation, code);
    return false;
}

static bool configure(MppCtx context, MppApi *api, int fps, int bitrate)
{
    MppEncCfg config = NULL;
    if (!check_mpp(mpp_enc_cfg_init(&config), "create encoder configuration"))
        return false;

    const struct { const char *key; int value; } settings[] = {
        {"prep:width", width}, {"prep:height", height},
        {"prep:hor_stride", width}, {"prep:ver_stride", height}, {"prep:format", MPP_FMT_YUV420SP},
        {"rc:mode", MPP_ENC_RC_MODE_CBR}, {"rc:bps_target", bitrate},
        {"rc:bps_min", bitrate * 3 / 4}, {"rc:bps_max", bitrate * 5 / 4},
        {"rc:fps_in_flex", 0}, {"rc:fps_in_num", fps}, {"rc:fps_in_denorm", 1},
        {"rc:fps_out_flex", 0}, {"rc:fps_out_num", fps}, {"rc:fps_out_denorm", 1},
        {"rc:gop", fps * 2}, {"codec:type", MPP_VIDEO_CodingAVC},
        {"h264:profile", 66}, {"h264:level", 31},
    };

    bool ok = check_mpp(api->control(context, MPP_ENC_GET_CFG, config), "get configuration");
    for (size_t i = 0; ok && i < sizeof(settings) / sizeof(settings[0]); ++i)
        ok = check_mpp(mpp_enc_cfg_set_s32(config, settings[i].key, settings[i].value), settings[i].key);
    if (ok)
        ok = check_mpp(api->control(context, MPP_ENC_SET_CFG, config), "set configuration");
    mpp_enc_cfg_deinit(config);

    MppEncHeaderMode headers = MPP_ENC_HEADER_MODE_EACH_IDR;
    return ok && check_mpp(api->control(context, MPP_ENC_SET_HEADER_MODE, &headers), "set header mode");
}

static bool encode(MppCtx context, MppApi *api, MppBuffer buffer)
{
    MppFrame frame = NULL;
    if (!check_mpp(mpp_frame_init(&frame), "create frame"))
        return false;
    mpp_frame_set_width(frame, width);
    mpp_frame_set_height(frame, height);
    mpp_frame_set_hor_stride(frame, width);
    mpp_frame_set_ver_stride(frame, height);
    mpp_frame_set_fmt(frame, MPP_FMT_YUV420SP);
    mpp_frame_set_buffer(frame, buffer);
    const bool submitted = check_mpp(api->encode_put_frame(context, frame), "submit frame");
    mpp_frame_deinit(&frame);
    if (!submitted)
        return false;

    MppPacket packet = NULL;
    if (!check_mpp(api->encode_get_packet(context, &packet), "get H.264 packet") || !packet)
        return false;
    const size_t bytes = mpp_packet_get_length(packet);
    const bool written = bytes && fwrite(mpp_packet_get_pos(packet), 1, bytes, stdout) == bytes &&
                         fflush(stdout) == 0;
    mpp_packet_deinit(&packet);
    return written;
}

static long positive_number(const char *text)
{
    char *end = NULL;
    const long value = strtol(text, &end, 10);
    return *text && !*end && value > 0 ? value : 0;
}

int main(int argc, char **argv)
{
    const long fps = argc == 3 ? positive_number(argv[1]) : 0;
    const long bitrate = argc == 3 ? positive_number(argv[2]) : 0;
    if (fps < 1 || fps > 12 || bitrate < 64000 || bitrate > 8000000) {
        fprintf(stderr, "Usage: %s FPS BITRATE_BPS < input.nv12 > output.h264\n", argv[0]);
        return 2;
    }

    MppCtx context = NULL;
    MppApi *api = NULL;
    MppBufferGroup group = NULL;
    MppBuffer buffer = NULL;
    int status = 1;
    RK_S64 timeout = 3000;
    if (!check_mpp(mpp_create(&context, &api), "create context") ||
        !check_mpp(mpp_init(context, MPP_CTX_ENC, MPP_VIDEO_CodingAVC), "initialise H.264") ||
        !check_mpp(api->control(context, MPP_SET_OUTPUT_TIMEOUT, &timeout), "set output timeout") ||
        !configure(context, api, (int)fps, (int)bitrate) ||
        !check_mpp(mpp_buffer_group_get_internal(&group, MPP_BUFFER_TYPE_DRM), "allocate DRM group") ||
        !check_mpp(mpp_buffer_get(group, &buffer, frame_bytes), "allocate input frame"))
        goto done;

    void *input = mpp_buffer_get_ptr(buffer);
    if (!input)
        goto done;
    for (;;) {
        const size_t bytes = fread(input, 1, frame_bytes, stdin);
        if (!bytes && feof(stdin)) {
            status = 0;
            break;
        }
        if (bytes != frame_bytes) {
            fprintf(stderr, "Incomplete NV12 frame (%zu bytes)\n", bytes);
            break;
        }
        if (!encode(context, api, buffer))
            break;
    }

done:
    if (context)
        mpp_destroy(context);
    if (buffer)
        mpp_buffer_put(buffer);
    if (group)
        mpp_buffer_group_put(group);
    return status;
}
