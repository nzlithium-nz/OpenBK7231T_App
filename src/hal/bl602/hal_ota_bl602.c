#if PLATFORM_BL602 || PLATFORM_BL616

#include "../../obk_config.h"
#include "../../new_common.h"
#include "../../new_cfg.h"
#include "../../httpserver/new_http.h"
#include "../../logging/logging.h"
#include "../hal_generic.h"	// HAL_Run_WDT() - feed watchdog during OTA
#include "lwip/sockets.h"
#include "lwip/ip_addr.h"
#include "lwip/inet.h"
#if PLATFORM_BL_NEW
#include "bflb_boot2.h"
#include "bflb_mtd.h"
#include "bflb_ota.h"
#include "bflb_flash.h"
#define bl_flash_read bflb_flash_read
#define bl_mtd_handle_t bflb_mtd_handle_t
#define bl_mtd_open bflb_mtd_open
#define HALPartition_Entry_Config bflb_partition_config_t
#define bl_boot2_get_active_entries bflb_boot2_get_active_entries
#define bl_mtd_close bflb_mtd_close
#define bl_mtd_erase bflb_mtd_erase
#define bl_mtd_write bflb_mtd_write
#define bl_boot2_update_ptable bflb_boot2_update_ptable
#define bl_mtd_close bflb_mtd_close
#define iot_sha256_context sha256_context
#define hal_boot2_get_active_partition bflb_boot2_get_active_partition
#define hal_boot2_get_active_entries bflb_boot2_get_active_entries
#define hal_boot2_update_ptable bflb_boot2_update_ptable
#define hal_update_mfg_ptable bflb_update_mfg_ptable
#define BL_MTD_PARTITION_NAME_FW_DEFAULT BFLB_MTD_PARTITION_NAME_FW_DEFAULT
#define BL_MTD_OPEN_FLAG_BACKUP BFLB_MTD_OPEN_FLAG_BACKUP
#else
#include <hal_boot2.h>
#include <bl_mtd.h>
#include <bl_flash.h>
#endif
#include <utils_sha256.h>

typedef struct ota_header {
	union {
		struct {
			uint8_t header[16];

			uint8_t type[4];//RAW XZ
			uint32_t len;//body len
			uint8_t pad0[8];

			uint8_t ver_hardware[16];
			uint8_t ver_software[16];

			uint8_t sha256[32];
#if !PLATFORM_BL_NEW
			uint32_t unpacked_len;//full len
#endif
		} s;
		uint8_t _pad[512];
	} u;
} ota_header_t;
#define OTA_HEADER_SIZE (sizeof(ota_header_t))

static int _check_ota_header(ota_header_t *ota_header, uint32_t *ota_len, int *use_xz)
{
	char str[33];//assume max segment size
	int i;

	memcpy(str, ota_header->u.s.header, sizeof(ota_header->u.s.header));
	str[sizeof(ota_header->u.s.header)] = '\0';
	puts("[OTA] [HEADER] ota header is ");
	puts(str);
	puts("\r\n");

	memcpy(str, ota_header->u.s.type, sizeof(ota_header->u.s.type));
	str[sizeof(ota_header->u.s.type)] = '\0';
	puts("[OTA] [HEADER] file type is ");
	puts(str);
	puts("\r\n");
	if (strstr(str, "XZ")) {
		*use_xz = 1;
	}
	else {
		*use_xz = 0;
	}

	memcpy(ota_len, &(ota_header->u.s.len), 4);
	printf("[OTA] [HEADER] file length (exclude ota header) is %lu\r\n", *ota_len);

	memcpy(str, ota_header->u.s.ver_hardware, sizeof(ota_header->u.s.ver_hardware));
	str[sizeof(ota_header->u.s.ver_hardware)] = '\0';
	puts("[OTA] [HEADER] ver_hardware is ");
	puts(str);
	puts("\r\n");

	memcpy(str, ota_header->u.s.ver_software, sizeof(ota_header->u.s.ver_software));
	str[sizeof(ota_header->u.s.ver_software)] = '\0';
	puts("[OTA] [HEADER] ver_software is ");
	puts(str);
	puts("\r\n");

	memcpy(str, ota_header->u.s.sha256, sizeof(ota_header->u.s.sha256));
	str[sizeof(ota_header->u.s.sha256)] = '\0';
	puts("[OTA] [HEADER] sha256 is ");
	for (i = 0; i < sizeof(ota_header->u.s.sha256); i++) {
		printf("%02X", str[i]);
	}
	puts("\r\n");

	return 0;
}

int http_rest_post_flash(http_request_t* request, int startaddr, int maxaddr)
{
	int total = 0;
	int towrite = request->bodylen;
	char* writebuf = request->bodystart;
	int writelen = request->bodylen;

	ADDLOG_DEBUG(LOG_FEATURE_OTA, "OTA post len %d", request->contentLength);

	int sockfd, i;
	int ret;
	struct hostent* hostinfo;
	uint8_t* recv_buffer;
	struct sockaddr_in dest;
	iot_sha256_context ctx;
	__attribute__((aligned(32))) uint8_t sha256_result[32];
	__attribute__((aligned(32))) uint8_t sha256_img[32];
	__attribute__((aligned(32))) bl_mtd_handle_t handle;
	//init_ota(startaddr);


#define OTA_PROGRAM_SIZE (512)
	int ota_header_found, use_xz;
	ota_header_t* ota_header = 0;

	ret = bl_mtd_open(BL_MTD_PARTITION_NAME_FW_DEFAULT, &handle, BL_MTD_OPEN_FLAG_BACKUP);
	if (ret)
	{
		return http_rest_error(request, -20, "Open Default FW partition failed");
	}

	recv_buffer = os_malloc(OTA_PROGRAM_SIZE);
	if(!recv_buffer) return http_rest_error(request, -20, "os_malloc failed");

	unsigned int buffer_offset, flash_offset, ota_addr;
	uint32_t bin_size, part_size, running_size;
	uint8_t activeID;
	HALPartition_Entry_Config ptEntry;

	activeID = hal_boot2_get_active_partition();

	printf("Starting OTA test. OTA bin addr is %p, incoming len %i\r\n", recv_buffer, writelen);

	printf("[OTA] [TEST] activeID is %u\r\n", activeID);

	if (hal_boot2_get_active_entries(BOOT2_PARTITION_TYPE_FW, &ptEntry))
	{
		printf("PtTable_Get_Active_Entries fail\r\n");
		os_free(recv_buffer);
		bl_mtd_close(handle);
		return http_rest_error(request, -20, "PtTable_Get_Active_Entries fail");
	}
	ota_addr = ptEntry.Address[!ptEntry.activeIndex];
	bin_size = ptEntry.maxLen[!ptEntry.activeIndex];
	part_size = ptEntry.maxLen[!ptEntry.activeIndex];
	running_size = ptEntry.maxLen[ptEntry.activeIndex];
	(void)part_size;
	/*XXX if you use bin_size is product env, you may want to set bin_size to the actual
	 * OTA BIN size, and also you need to splilt XIP_SFlash_Erase_With_Lock into
	 * serveral pieces. Partition size vs bin_size check is also needed
	 */
	printf("Starting OTA test. OTA size is %lu\r\n", bin_size);

	printf("[OTA] [TEST] activeIndex is %u, use OTA address=%08x\r\n", ptEntry.activeIndex, (unsigned int)ota_addr);

	printf("[OTA] [TEST] Erase flash with size %lu...", bin_size);
	hal_update_mfg_ptable();

	//Erase in chunks, because erasing everything at once is slow and causes issues with http connection
	uint32_t erase_offset = 0;
	uint32_t erase_len = 0;
	while (erase_offset < bin_size)
	{
		erase_len = bin_size - erase_offset;
		if (erase_len > 0x10000)
		{
			erase_len = 0x10000; //Erase in 64kb chunks
		}
		HAL_Run_WDT();	// feed 3s watchdog before the long (XIP-off) block erase
		bl_mtd_erase(handle, erase_offset, erase_len);
		HAL_Run_WDT();	// and again right after
		printf("[OTA] Erased:  %lu / %lu \r\n", erase_offset, erase_len);
		erase_offset += erase_len;
		rtos_delay_milliseconds(10);
	}
	printf("[OTA] Done\r\n");

	if (request->contentLength >= 0)
	{
		towrite = request->contentLength;
	}

	// get header
	// recv_buffer	
	//buffer_offset = 0;
	//do {
	//	int take_len;

	//	take_len = OTA_PROGRAM_SIZE - buffer_offset;

	//	memcpy(recv_buffer + buffer_offset, writebuf, writelen);
	//	buffer_offset += writelen;


	//	if (towrite > 0) {
	//		writebuf = request->received;
	//		writelen = recv(request->fd, writebuf, request->receivedLenmax, 0);
	//		if (writelen < 0) {
	//			ADDLOG_DEBUG(LOG_FEATURE_OTA, "recv returned %d - end of data - remaining %d", writelen, towrite);
	//		}
	//	}
	//} while(true)

	buffer_offset = 0;
	flash_offset = 0;
	ota_header = 0;
	use_xz = 0;

	utils_sha256_init(&ctx);
	utils_sha256_starts(&ctx);
	memset(sha256_result, 0, sizeof(sha256_result));
	do
	{
		char* useBuf = writebuf;
		int useLen = writelen;

		if (ota_header == 0)
		{
			int take_len;

			// how much left for header?
			take_len = OTA_PROGRAM_SIZE - buffer_offset;
			// clamp to available len
			if (take_len > useLen)
				take_len = useLen;
			printf("Header takes %i. ", take_len);
			memcpy(recv_buffer + buffer_offset, writebuf, take_len);
			buffer_offset += take_len;
			useBuf = writebuf + take_len;
			useLen = writelen - take_len;

			if (buffer_offset >= OTA_PROGRAM_SIZE)
			{
				ota_header = (ota_header_t*)recv_buffer;
				if (strncmp((const char*)ota_header, "BL60X_OTA", 9))
				{
					return http_rest_error(request, -20, "Invalid header ident");
				}
			}
		}


		if (ota_header && useLen)
		{


			if (flash_offset + useLen >= part_size)
			{
				return http_rest_error(request, -20, "Too large bin");
			}
#if !PLATFORM_BL_NEW
			if (ota_header->u.s.unpacked_len != 0xFFFFFFFF && running_size < ota_header->u.s.unpacked_len)
			{
				ADDLOG_ERROR(LOG_FEATURE_OTA, "Unpacked OTA image size (%u) is bigger than running partition size (%u)", ota_header->u.s.unpacked_len, running_size);
				return http_rest_error(request, -20, "");
			}
#endif
			//ADDLOG_DEBUG(LOG_FEATURE_OTA, "%d bytes to write", writelen);
			//add_otadata((unsigned char*)writebuf, writelen);

			ADDLOG_DEBUG(LOG_FEATURE_OTA, "Writelen %i at 0x%X", useLen, flash_offset);
			utils_sha256_update(&ctx, (byte*)useBuf, useLen);
			bl_mtd_write(handle, flash_offset, useLen, (byte*)useBuf);
			flash_offset += useLen;
		}

		total += writelen;
		startaddr += writelen;
		towrite -= writelen;

		HAL_Run_WDT();	// feed 3s watchdog each write/recv chunk during OTA
		taskYIELD();

		if (towrite > 0)
		{
			writebuf = request->received;
			writelen = recv(request->fd, writebuf, request->receivedLenmax, 0);
			if (writelen < 0)
			{
				ADDLOG_DEBUG(LOG_FEATURE_OTA, "recv returned %d - end of data - remaining %d", writelen, towrite);
			}
		}
	} while ((towrite > 0) && (writelen >= 0));

	if (ota_header == 0)
	{
		return http_rest_error(request, -20, "No header found");
	}
	utils_sha256_finish(&ctx, sha256_result);
	puts("\r\nCalculated SHA256 Checksum:");
	for (i = 0; i < sizeof(sha256_result); i++)
	{
		printf("%02X", sha256_result[i]);
	}
	puts("\r\nHeader SHA256 Checksum:");
	for (i = 0; i < sizeof(sha256_result); i++)
	{
		printf("%02X", ota_header->u.s.sha256[i]);
	}
	if (memcmp(ota_header->u.s.sha256, sha256_result, sizeof(sha256_img)))
	{
		/*Error found*/
		return http_rest_error(request, -20, "SHA256 NOT Correct");
	}
	printf("[OTA] [TCP] prepare OTA partition info\r\n");
	ptEntry.len = total;
	printf("[OTA] [TCP] Update PARTITION, partition len is %lu\r\n", ptEntry.len);
	HAL_Run_WDT();	// feed before the partition-table flash commit
	hal_boot2_update_ptable(&ptEntry);
	printf("[OTA] [TCP] Rebooting\r\n");
	//close_ota();
	os_free(recv_buffer);
	utils_sha256_free(&ctx);
	bl_mtd_close(handle);

	ADDLOG_DEBUG(LOG_FEATURE_OTA, "%d total bytes written", total);
	http_setup(request, httpMimeTypeJson);
	hprintf255(request, "{\"size\":%d}", total);
	poststr(request, NULL);
	CFG_IncrementOTACount();
	return 0;
}

// --- NZL: pull-OTA for BL602 ------------------------------------------------
// The web-upload OTA path crashes the BL602 in the inbound WiFi RX burst, and
// ota_http was never implemented for this chip. Here we PULL instead: open a
// socket, GET the file, skip the response headers, then hand the live socket to
// the (proven) http_rest_post_flash() writer. The device drives the read pace,
// so there is no inbound burst to overrun the stack.
int HAL_OTA_PullFromHTTP_BL602(const char *url)
{
	char host[128];
	char path[192];
	int port = 80;
	const char *p = url;

	if (!strncmp(p, "http://", 7)) p += 7;
	else if (!strncmp(p, "https://", 8)) { printf("[OTA-HTTP] https not supported, use http://\r\n"); return -1; }

	int i = 0;
	while (*p && *p != ':' && *p != '/' && i < (int)sizeof(host) - 1) host[i++] = *p++;
	host[i] = 0;
	if (*p == ':') { p++; port = atoi(p); while (*p && *p != '/') p++; }
	if (*p == '/') { strncpy(path, p, sizeof(path) - 1); path[sizeof(path) - 1] = 0; }
	else strcpy(path, "/");

	// parse dotted-quad host (DNS not available here; use an IP)
	unsigned int oct[4]; const char *q = host; int oi = 0;
	while (oi < 4) {
		oct[oi++] = (unsigned int)atoi(q);
		char *dot = strchr(q, '.');
		if (!dot) break;
		q = dot + 1;
	}
	if (oi != 4 || oct[0] > 255 || oct[1] > 255 || oct[2] > 255 || oct[3] > 255) {
		printf("[OTA-HTTP] host '%s' must be an IP (DNS not supported) - use http://<ip>/...\r\n", host);
		return -1;
	}
	struct sockaddr_in dest;
	memset(&dest, 0, sizeof(dest));
	dest.sin_family = AF_INET;
	dest.sin_port = htons(port);
	dest.sin_addr.s_addr = htonl((oct[0] << 24) | (oct[1] << 16) | (oct[2] << 8) | oct[3]);
	printf("[OTA-HTTP] GET %s from %s:%d\r\n", path, host, port);

	int fd = socket(AF_INET, SOCK_STREAM, 0);
	if (fd < 0) { printf("[OTA-HTTP] socket fail\r\n"); return -1; }
	if (connect(fd, (struct sockaddr *)&dest, sizeof(dest)) < 0) {
		printf("[OTA-HTTP] connect fail\r\n"); lwip_close(fd); return -1;
	}

	char req[320];
	int rl = snprintf(req, sizeof(req),
		"GET %s HTTP/1.0\r\nHost: %s\r\nUser-Agent: obk-bl602\r\nConnection: close\r\n\r\n", path, host);
	if (send(fd, req, rl, 0) != rl) { printf("[OTA-HTTP] send fail\r\n"); lwip_close(fd); return -1; }

	// read until end of response headers
	char *buf = (char *)os_malloc(2048);
	if (!buf) { lwip_close(fd); return -1; }
	int total = 0, hdrend = -1, code = 0, contentLength = -1;
	while (total < 2047) {
		int n = recv(fd, buf + total, 2047 - total, 0);
		if (n <= 0) break;
		total += n; buf[total] = 0;
		char *e = strstr(buf, "\r\n\r\n");
		if (e) { hdrend = (int)((e + 4) - buf); break; }
	}
	if (hdrend < 0) { printf("[OTA-HTTP] no HTTP headers\r\n"); os_free(buf); lwip_close(fd); return -1; }
	{ char *sp = strchr(buf, ' '); if (sp) code = atoi(sp + 1); }
	for (char *h = buf; h < buf + hdrend - 15; h++) {
		static const char *CL = "content-length:";
		int k = 0;
		while (k < 15 && (h[k] | 0x20) == CL[k]) k++;
		if (k == 15) { contentLength = atoi(h + 15); break; }
	}
	if (code != 200) { printf("[OTA-HTTP] server returned HTTP %d\r\n", code); os_free(buf); lwip_close(fd); return -1; }
	printf("[OTA-HTTP] HTTP 200, content-length %d, %d body bytes buffered\r\n", contentLength, total - hdrend);

	// Hand the socket to the proven flash writer. bodystart = bytes already read
	// past the headers; it recv()s the remainder from request->fd itself.
	char replybuf[300];
	http_request_t rq;
	memset(&rq, 0, sizeof(rq));
	rq.fd = fd;
	rq.received = buf;
	rq.receivedLenmax = 2048 - 2;
	rq.bodystart = buf + hdrend;
	rq.bodylen = total - hdrend;
	rq.contentLength = contentLength;
	rq.reply = replybuf;
	rq.replylen = 0;
	rq.replymaxlen = sizeof(replybuf) - 1;
	rq.responseCode = HTTP_RESPONSE_OK;

	int r = http_rest_post_flash(&rq, 0, 0);
	os_free(buf);
	lwip_close(fd);
	if (r == 0) {
		printf("[OTA-HTTP] SUCCESS - rebooting into new slot in 3s\r\n");
		RESET_ScheduleModuleReset(3);
	} else {
		printf("[OTA-HTTP] FAILED (r=%d)\r\n", r);
	}
	return r;
}

int HAL_FlashRead(char*buffer, int readlen, int startaddr) {
	int res;
	res = bl_flash_read(startaddr, (uint8_t *)buffer, readlen);
	return res;
}

#endif // PLATFORM_BL602
