/* Il +Drive visto da un computer (emu/transfer.py Client, tools/wav2dt.py), in C,
 * per il pannello +DRIVE del plugin: le richieste MIDI RPC vanno agli handler
 * veri del firmware emulato (dt_rt_rpc). */
#include "dtcore.h"
#include "internal.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define RD_READ_DIR 0x10
#define RD_CREATE_DIR 0x11
#define RD_DELETE_DIR 0x12
#define RD_DELETE_FILE 0x20
#define RD_OPEN_WRITE 0x40
#define RD_CLOSE_WRITE 0x41
#define RD_WRITE_FILE 0x42
#define RD_CHUNK 0x2000
#define RD_TIMEOUT 20000

static void put32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16); p[2] = (uint8_t)(v >> 8); p[3] = (uint8_t)v;
}

static uint32_t get32(const uint8_t *p)
{
    return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
}

/* Client._ok: risposta che comincia con 1. -> 0, o un errore con il testo */
static int rpc_ok(dt_rt *rt, uint8_t rid, const uint8_t *body, size_t n, uint8_t **rep, size_t *rn,
                  char *err, size_t errlen, const char *what)
{
    uint8_t id = 0;
    int r = dt_rt_rpc(rt, rid, body, n, &id, rep, rn, RD_TIMEOUT);
    if (r) {
        dt_errf(err, errlen, "%s: il firmware non risponde (RPC 0x%02x)", what, rid);
        return r;
    }
    if (!*rn || (*rep)[0] != 1) {
        dt_errf(err, errlen, "%s: il firmware risponde %02x %02x", what, id, *rn ? (*rep)[0] : 0);
        free(*rep);
        *rep = NULL;
        return DT_ERR_IO;
    }
    return DT_OK;
}

static int path_call(dt_rt *rt, uint8_t rid, const char *path, char *err, size_t errlen, const char *what)
{
    uint8_t *rep = NULL;
    size_t rn = 0;
    int r = rpc_ok(rt, rid, (const uint8_t *)path, strlen(path) + 1, &rep, &rn, err, errlen, what);
    free(rep);
    return r;
}

int dt_drive_mkdir(dt_rt *rt, const char *path, char *err, size_t errlen)
{
    return path_call(rt, RD_CREATE_DIR, path, err, errlen, "crea cartella");
}

int dt_drive_rmdir(dt_rt *rt, const char *path, char *err, size_t errlen)
{
    return path_call(rt, RD_DELETE_DIR, path, err, errlen, "elimina cartella");
}

int dt_drive_rm(dt_rt *rt, const char *path, char *err, size_t errlen)
{
    return path_call(rt, RD_DELETE_FILE, path, err, errlen, "elimina");
}

/* prima i file e le cartelle dentro, poi la cartella: come Transfer, che cancella anche una cartella piena */
int dt_drive_rmtree(dt_rt *rt, const char *path, char *err, size_t errlen)
{
    dt_drive_entry *v = NULL;
    size_t n = 0, i;
    int r = dt_drive_ls(rt, path, &v, &n, err, errlen);
    if (r)
        return r;
    for (i = 0; i < n && !r; i++) {
        size_t pl = strlen(path) + strlen(v[i].name) + 2;
        char *c = (char *)malloc(pl);
        if (!c) {
            r = DT_ERR_NOMEM;
            break;
        }
        snprintf(c, pl, "%s%s%s", path, strcmp(path, "/") ? "/" : "", v[i].name);
        r = v[i].type == 'D' ? dt_drive_rmtree(rt, c, err, errlen) : dt_drive_rm(rt, c, err, errlen);
        free(c);
    }
    free(v);
    return r ? r : dt_drive_rmdir(rt, path, err, errlen);
}

/* Client.ls + parse_dir */
int dt_drive_ls(dt_rt *rt, const char *path, dt_drive_entry **out, size_t *count, char *err, size_t errlen)
{
    uint8_t id = 0, *rep = NULL;
    size_t rn = 0, i = 0, n = 0, cap = 0;
    dt_drive_entry *v = NULL;
    *out = NULL;
    *count = 0;
    if (dt_rt_rpc(rt, RD_READ_DIR, (const uint8_t *)path, strlen(path) + 1, &id, &rep, &rn, RD_TIMEOUT)) {
        dt_errf(err, errlen, "lettura di %s: il firmware non risponde", path);
        return DT_ERR_IO;
    }
    while (i + 10 <= rn) {
        size_t j = i + 10;
        while (j < rn && rep[j])
            j++;
        if (j >= rn)
            break;
        if (n == cap) {
            cap = cap ? 2 * cap : 32;
            v = (dt_drive_entry *)realloc(v, cap * sizeof *v);
            if (!v) {
                free(rep);
                return DT_ERR_NOMEM;
            }
        }
        memset(&v[n], 0, sizeof v[n]);
        v[n].hash = get32(rep + i);
        v[n].size = get32(rep + i + 4);
        v[n].protected_ = rep[i + 8];
        v[n].type = (char)rep[i + 9];
        snprintf(v[n].name, sizeof v[n].name, "%.*s", (int)(j - i - 10), (const char *)rep + i + 10);
        n++;
        i = j + 1;
    }
    free(rep);
    *out = v;
    *count = n;
    return DT_OK;
}

/* Client.put: Open, Write a blocchi da 0x2000, Close */
int dt_drive_put(dt_rt *rt, const char *path, const uint8_t *data, size_t len,
                 void (*progress)(void *ctx, size_t off, size_t total), void *ctx, char *err, size_t errlen)
{
    uint8_t *body, *rep = NULL;
    size_t rn = 0, off = 0, pl = strlen(path) + 1;
    uint32_t handle;
    int r;
    body = (uint8_t *)malloc(12 + RD_CHUNK + pl);
    if (!body)
        return DT_ERR_NOMEM;
    put32(body, (uint32_t)len);
    memcpy(body + 4, path, pl);
    r = rpc_ok(rt, RD_OPEN_WRITE, body, 4 + pl, &rep, &rn, err, errlen, "apri");
    if (r) {
        free(body);
        return r;
    }
    if (rn < 5) {
        free(rep);
        free(body);
        dt_errf(err, errlen, "apri %s: risposta corta", path);
        return DT_ERR_IO;
    }
    handle = get32(rep + 1);
    free(rep);
    while (off < len) {
        size_t k = len - off < RD_CHUNK ? len - off : RD_CHUNK;
        put32(body, handle);
        put32(body + 4, (uint32_t)k);
        put32(body + 8, (uint32_t)off);
        memcpy(body + 12, data + off, k);
        r = rpc_ok(rt, RD_WRITE_FILE, body, 12 + k, &rep, &rn, err, errlen, "scrivi");
        free(rep);
        rep = NULL;
        if (r) {
            free(body);
            return r;
        }
        off += k;
        if (progress)
            progress(ctx, off, len);
    }
    put32(body, handle);
    put32(body + 4, (uint32_t)len);
    r = rpc_ok(rt, RD_CLOSE_WRITE, body, 8, &rep, &rn, err, errlen, "chiudi");
    free(rep);
    free(body);
    return r;
}

/* ------------------------------------------------------- tools/wav2dt.py */
static uint32_t le32(const uint8_t *p)
{
    return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static uint16_t le16(const uint8_t *p)
{
    return (uint16_t)(p[0] | p[1] << 8);
}

int dt_wav2dt(const uint8_t *wav, size_t len, uint8_t **out, size_t *out_len, char *err, size_t errlen)
{
    size_t pos = 12, data_off = 0, data_len = 0, nframes, nout, i;
    int channels = 0, width = 0, have_fmt = 0, c;
    uint32_t rate = 0;
    int16_t *fr;
    uint8_t *blob;
    *out = NULL;
    *out_len = 0;
    if (len < 12 || memcmp(wav, "RIFF", 4) || memcmp(wav + 8, "WAVE", 4)) {
        dt_errf(err, errlen, "non e' un file WAV");
        return DT_ERR_FORMAT;
    }
    while (pos + 8 <= len) {
        uint32_t sz = le32(wav + pos + 4);
        const uint8_t *d = wav + pos + 8;
        size_t avail = len - pos - 8 < sz ? len - pos - 8 : sz;
        if (!memcmp(wav + pos, "fmt ", 4) && avail >= 16) {
            uint16_t tag = le16(d);
            if (tag == 0xFFFE && avail >= 26)
                tag = le16(d + 24);                  /* WAVE_FORMAT_EXTENSIBLE: il sottoformato */
            if (tag != 1) {
                dt_errf(err, errlen, "WAV non PCM (formato %u)", tag);
                return DT_ERR_FORMAT;
            }
            channels = le16(d + 2);
            rate = le32(d + 4);
            width = (le16(d + 14) + 7) / 8;
            have_fmt = 1;
        } else if (!memcmp(wav + pos, "data", 4)) {
            data_off = pos + 8;
            data_len = avail;
        }
        pos += 8 + sz + (sz & 1);
    }
    if (!have_fmt || !data_off) {
        dt_errf(err, errlen, "WAV senza fmt o data");
        return DT_ERR_FORMAT;
    }
    if (channels != 1 && channels != 2) {
        dt_errf(err, errlen, "%d canali: solo mono e stereo", channels);
        return DT_ERR_FORMAT;
    }
    if (width < 1 || width > 4) {
        dt_errf(err, errlen, "campioni da %d byte non supportati", width);
        return DT_ERR_FORMAT;
    }
    nframes = data_len / (size_t)(width * channels);       /* readframes: frame interi */
    fr = (int16_t *)malloc((nframes ? nframes : 1) * channels * sizeof *fr);
    if (!fr)
        return DT_ERR_NOMEM;
    for (i = 0; i < nframes; i++)
        for (c = 0; c < channels; c++) {
            const uint8_t *s = wav + data_off + (i * channels + c) * width;
            int32_t v;
            if (width == 1)
                v = (s[0] - 128) * 256;
            else if (width == 2)
                v = (int16_t)le16(s);
            else if (width == 3)
                v = ((int32_t)((uint32_t)s[0] << 8 | (uint32_t)s[1] << 16 | (uint32_t)s[2] << 24) >> 8) >> 8;
            else
                v = (int32_t)le32(s) >> 16;
            fr[i * channels + c] = (int16_t)v;
        }
    /* _resample: lineare, round() di Python (meta' al pari) */
    if (rate != 48000 && nframes) {
        double ratio;
        int16_t *o;
        nout = (size_t)nearbyint((double)((int64_t)nframes * 48000) / rate);
        if (nout < 1)
            nout = 1;
        ratio = nout > 1 ? (double)(nframes - 1) / (double)(nout - 1) : 0;
        o = (int16_t *)malloc(nout * channels * sizeof *o);
        if (!o) {
            free(fr);
            return DT_ERR_NOMEM;
        }
        for (i = 0; i < nout; i++) {
            double p = (double)i * ratio, t;
            size_t lo = (size_t)p, hi = lo + 1 < nframes ? lo + 1 : nframes - 1;
            t = p - (double)lo;
            for (c = 0; c < channels; c++) {
                double a = fr[lo * channels + c], b = fr[hi * channels + c];
                o[i * channels + c] = (int16_t)nearbyint(a + (b - a) * t);
            }
        }
        free(fr);
        fr = o;
        nframes = nout;
    }
    /* build_container */
    *out_len = 0x40 + nframes * channels * 2;
    blob = (uint8_t *)calloc(1, *out_len);
    if (!blob) {
        free(fr);
        return DT_ERR_NOMEM;
    }
    put32(blob, 1);
    if (channels == 2)
        blob[1] = 1;
    put32(blob + 4, (uint32_t)(nframes * channels * 2));
    put32(blob + 8, (uint32_t)(nframes * channels * 2));
    for (i = 0; i < nframes * channels; i++) {
        blob[0x40 + 2 * i] = (uint8_t)((uint16_t)fr[i] >> 8);
        blob[0x40 + 2 * i + 1] = (uint8_t)fr[i];
    }
    free(fr);
    *out = blob;
    return DT_OK;
}
