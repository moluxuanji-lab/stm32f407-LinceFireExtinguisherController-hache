

#include <string.h>
#include <stdbool.h>
#include <math.h>
#include <rtthread.h>
#include <rtdevice.h>
#include <board.h>
#include "devETH.h"
#include "devTRDP.h"

//#define REMOTE_COMID        2260    //send data COMID
#define PROTOCOL_VERSION    0X0100  //protocl version 1.0
#define FCS_SEED 0xFFFFFFFFu        //pd_header fcs seed
const uint16_t sendComID[4][2]  = {{10013,10013},{10013,10013},{10013,10013},{10013,10013}};//{A-A,A-B},{B-A,B-B},{C-A,C-B},{D-A,D-B}
const uint16_t rcvComID[4][2]   = {{20013,20013},{20013,20013},{20013,20013},{20013,20013}};//{A-A,A-B},{B-A,B-B},{C-A,C-B},{D-A,D-B}

struct{
    uint32_t sendComid[2];
    uint32_t rcvComid[2];
    uint32_t sequenceCounter;
    trdpDecodeHandler_f trdpDecodeHandler;
    uint8_t carriageNum;
}trdpContext;

static uint32_t trdpCRC32 (const void* data, uint32_t dataLen, uint32_t fcs);
static uint16_t trdpCRC16 (const void* data, uint32_t dataLen, uint16_t fcs);
static void trdpHeaderInit(trdpHeader_t* pTrdpHeader,uint16_t dataLen,uint8_t chn);
static void trdpHeaderFormate(trdpHeader_t* pTrdpHeader);
static void devTrdpDecode(void* data,uint16_t dataLen,uint8_t chn);

uint16_t u16EndianSwitch(uint16_t data);
uint32_t u32EndianSwitch(uint32_t data);

void devTrdpInit(trdpDecodeHandler_f trdpDecodeHandler,uint8_t carriageNum){
    rt_memset(&trdpContext,0,sizeof(trdpContext));

    trdpContext.sendComid[0] = sendComID[carriageNum][0];
    trdpContext.rcvComid[0] = rcvComID[carriageNum][0];
    trdpContext.sendComid[1] = sendComID[carriageNum][1];
    trdpContext.rcvComid[1] = rcvComID[carriageNum][1];

    trdpContext.carriageNum = carriageNum;
    trdpContext.trdpDecodeHandler = trdpDecodeHandler;
    devETHInit(devTrdpDecode,devTrdpDecode,trdpContext.carriageNum);
}

static void devTrdpDecode(void* data,uint16_t dataLen,uint8_t chn){
    if(0x00==devTrdpCheck(data,dataLen,chn) && NULL!=trdpContext.trdpDecodeHandler){
        static uint8_t chnSelCount = 3;
        //trdpHeader_t* pTrdpHeader = (trdpHeader_t*)data;
        uint8_t headLen = sizeof(trdpHeader_t);
        uint8_t* pData = headLen+(uint8_t *)data;
        uint16_t len = dataLen-headLen;
        
        if(0x00 == chn){
            chnSelCount = 3;
            trdpContext.trdpDecodeHandler(pData,len);
        }else{
            if(0x00 < chnSelCount){
                chnSelCount--;
            }else{
                trdpContext.trdpDecodeHandler(pData,len);
            }
        }
    }
}

int8_t devTrdpCheck(void* code,uint16_t codeLen,uint8_t chn){
    trdpHeader_t* pTrdpHeader = (trdpHeader_t*)code;
    //uint8_t* pData = 40 + (uint8_t *)code;
    //uint32_t dataLen = pTrdpHeader->datasetLength;
    int8_t ret = -1;
    //const uint8_t crcLen = 0x02;
    
#if 1 //enable check
    //pTrdpHeader->datasetLength = u32EndianSwitch(pTrdpHeader->datasetLength);
    //pTrdpHeader->comId = u32EndianSwitch(pTrdpHeader->comId);
    //pTrdpHeader->frameCheckSum = u32EndianSwitch(pTrdpHeader->frameCheckSum);
    
    if((40+u32EndianSwitch(pTrdpHeader->datasetLength)) > codeLen){
        goto exit;
    }
    if(u32EndianSwitch(pTrdpHeader->comId) != trdpContext.rcvComid[chn]){
        goto exit;
    }
    
    if(pTrdpHeader->frameCheckSum != trdpCRC32(pTrdpHeader,sizeof(trdpHeader_t)-4,FCS_SEED)){
        goto exit;
    }
    
//    if(0x04 == crcLen){
//         uint32_t* pCrc32 = (uint32_t *) (pData+dataLen-4);
//         
//         if(*pCrc32 != trdpCRC32(pData,dataLen-4,FCS_SEED)){
//            goto exit;
//        }
//    }else{
//        uint16_t* pCrc16 = (uint16_t *) (pData+dataLen-2);
//        
//        if(*pCrc16 != trdpCRC16(pData,dataLen-2,FCS_SEED&0x00FFFF)){
//            goto exit;
//        }
//    }
    
#endif
    
    ret = 0x00;
exit:
    return ret;
}


int8_t devTrdpSend(uint8_t carriageNum,uint8_t chn,void* data,uint16_t dataLen){
    uint8_t* pCode = NULL;
    uint16_t codeLen = 0;
    int8_t ret = -1;
    const uint8_t crcLen = 0x02;
    
    if(dataLen > 8){
        codeLen = 40+dataLen;
        pCode = rt_malloc(codeLen);
    }else{
        return ret;
    }
    
    if(NULL != pCode){
        trdpHeader_t* pTrdpHeader = NULL;
        uint8_t* pData = NULL;
        uint32_t* pDataCRC32 = NULL;
        uint16_t* pDataCRC16 = NULL;
        uint8_t chn = 0;
        
        for(chn=0; chn<2; chn++){
            rt_memset(pCode,0,codeLen);
            pData = pCode+40;
            rt_memcpy(pData,(uint8_t *)data,dataLen);
            if(0x04 == crcLen){
                pDataCRC32 = (uint32_t *)(pCode+40+dataLen-4);
            }else{
                pDataCRC16 = (uint16_t *)(pCode+40+dataLen-2);
            }
            
            pTrdpHeader = (trdpHeader_t *)pCode;
            trdpHeaderInit(pTrdpHeader,dataLen,chn);
            trdpHeaderFormate(pTrdpHeader);
            pTrdpHeader->frameCheckSum = trdpCRC32(pTrdpHeader,sizeof(trdpHeader_t)-4,FCS_SEED);
            if(0x04 == crcLen){
                *pDataCRC32 = trdpCRC32(pData,dataLen,FCS_SEED);
            }else{
                *pDataCRC16 = 0x00;//trdpCRC16(pData,dataLen,FCS_SEED&0x0FFFF);
            }
            
            ret = devMulticastSend(chn,pCode,codeLen);
            //rt_thread_mdelay(50);
        }
        
        rt_free(pCode);
        trdpContext.sequenceCounter++;
    }

    return ret;
}

uint32_t u32EndianSwitch(uint32_t data){
    uint8_t* pData = (uint8_t *) &data;
    uint8_t tmp = 0;
    
    tmp = *(pData);
    *(pData) = *(pData+3);
    *(pData+3) = tmp;
    
    tmp = *(pData+1);
    *(pData+1) = *(pData+2);
    *(pData+2) = tmp;
    
    return data;
}

uint16_t u16EndianSwitch(uint16_t data){
    uint8_t* pData = (uint8_t *) &data;
    uint8_t tmp = 0;
    
    tmp = *(pData);
    *(pData) = *(pData+1);
    *(pData+1) = tmp;
    
    return data;
}

static void trdpHeaderFormate(trdpHeader_t* pTrdpHeader){
    pTrdpHeader->sequenceCounter = u32EndianSwitch(pTrdpHeader->sequenceCounter);
    pTrdpHeader->protocolVersion = u16EndianSwitch(pTrdpHeader->protocolVersion);
    pTrdpHeader->msgType = u16EndianSwitch(pTrdpHeader->msgType);
    pTrdpHeader->comId = u32EndianSwitch(pTrdpHeader->comId);
    pTrdpHeader->etbTopoCnt = u32EndianSwitch(pTrdpHeader->etbTopoCnt);
    pTrdpHeader->opTrnTopoCnt = u32EndianSwitch(pTrdpHeader->opTrnTopoCnt);
    pTrdpHeader->datasetLength = u32EndianSwitch(pTrdpHeader->datasetLength);
    pTrdpHeader->reserved = u32EndianSwitch(pTrdpHeader->reserved);
    pTrdpHeader->replyComId = u32EndianSwitch(pTrdpHeader->replyComId);
    pTrdpHeader->replyIpAddress = u32EndianSwitch(pTrdpHeader->replyIpAddress);
    pTrdpHeader->frameCheckSum = u32EndianSwitch(pTrdpHeader->frameCheckSum);
}

static void trdpHeaderInit(trdpHeader_t* pTrdpHeader,uint16_t dataLen,uint8_t chn){
    pTrdpHeader->sequenceCounter = trdpContext.sequenceCounter;
    pTrdpHeader->protocolVersion = PROTOCOL_VERSION;
    pTrdpHeader->msgType = TRDP_MSG_PD;
    pTrdpHeader->comId = trdpContext.sendComid[chn];
    pTrdpHeader->etbTopoCnt = 0;
    pTrdpHeader->opTrnTopoCnt = 0;
    pTrdpHeader->datasetLength = dataLen;
    pTrdpHeader->reserved = 0;
    pTrdpHeader->replyComId = 0;
    pTrdpHeader->replyIpAddress = 0;
    pTrdpHeader->frameCheckSum = 0;
}


static uint32_t trdpCRC32 (const void* data, uint32_t dataLen, uint32_t fcs){
    const uint32_t fcs_table[256]={
        0x00000000u, 0x77073096u, 0xee0e612cu, 0x990951bau,
        0x076dc419u, 0x706af48fu, 0xe963a535u, 0x9e6495a3u,
        0x0edb8832u, 0x79dcb8a4u, 0xe0d5e91eu, 0x97d2d988u,
        0x09b64c2bu, 0x7eb17cbdu, 0xe7b82d07u, 0x90bf1d91u,
        0x1db71064u, 0x6ab020f2u, 0xf3b97148u, 0x84be41deu,
        0x1adad47du, 0x6ddde4ebu, 0xf4d4b551u, 0x83d385c7u,
        0x136c9856u, 0x646ba8c0u, 0xfd62f97au, 0x8a65c9ecu,
        0x14015c4fu, 0x63066cd9u, 0xfa0f3d63u, 0x8d080df5u,
        0x3b6e20c8u, 0x4c69105eu, 0xd56041e4u, 0xa2677172u,
        0x3c03e4d1u, 0x4b04d447u, 0xd20d85fdu, 0xa50ab56bu,
        0x35b5a8fau, 0x42b2986cu, 0xdbbbc9d6u, 0xacbcf940u,
        0x32d86ce3u, 0x45df5c75u, 0xdcd60dcfu, 0xabd13d59u,
        0x26d930acu, 0x51de003au, 0xc8d75180u, 0xbfd06116u,
        0x21b4f4b5u, 0x56b3c423u, 0xcfba9599u, 0xb8bda50fu,
        0x2802b89eu, 0x5f058808u, 0xc60cd9b2u, 0xb10be924u,
        0x2f6f7c87u, 0x58684c11u, 0xc1611dabu, 0xb6662d3du,
        0x76dc4190u, 0x01db7106u, 0x98d220bcu, 0xefd5102au,
        0x71b18589u, 0x06b6b51fu, 0x9fbfe4a5u, 0xe8b8d433u,
        0x7807c9a2u, 0x0f00f934u, 0x9609a88eu, 0xe10e9818u,
        0x7f6a0dbbu, 0x086d3d2du, 0x91646c97u, 0xe6635c01u,
        0x6b6b51f4u, 0x1c6c6162u, 0x856530d8u, 0xf262004eu,
        0x6c0695edu, 0x1b01a57bu, 0x8208f4c1u, 0xf50fc457u,
        0x65b0d9c6u, 0x12b7e950u, 0x8bbeb8eau, 0xfcb9887cu,
        0x62dd1ddfu, 0x15da2d49u, 0x8cd37cf3u, 0xfbd44c65u,
        0x4db26158u, 0x3ab551ceu, 0xa3bc0074u, 0xd4bb30e2u,
        0x4adfa541u, 0x3dd895d7u, 0xa4d1c46du, 0xd3d6f4fbu,
        0x4369e96au, 0x346ed9fcu, 0xad678846u, 0xda60b8d0u,
        0x44042d73u, 0x33031de5u, 0xaa0a4c5fu, 0xdd0d7cc9u,
        0x5005713cu, 0x270241aau, 0xbe0b1010u, 0xc90c2086u,
        0x5768b525u, 0x206f85b3u, 0xb966d409u, 0xce61e49fu,
        0x5edef90eu, 0x29d9c998u, 0xb0d09822u, 0xc7d7a8b4u,
        0x59b33d17u, 0x2eb40d81u, 0xb7bd5c3bu, 0xc0ba6cadu,
        0xedb88320u, 0x9abfb3b6u, 0x03b6e20cu, 0x74b1d29au,
        0xead54739u, 0x9dd277afu, 0x04db2615u, 0x73dc1683u,
        0xe3630b12u, 0x94643b84u, 0x0d6d6a3eu, 0x7a6a5aa8u,
        0xe40ecf0bu, 0x9309ff9du, 0x0a00ae27u, 0x7d079eb1u,
        0xf00f9344u, 0x8708a3d2u, 0x1e01f268u, 0x6906c2feu,
        0xf762575du, 0x806567cbu, 0x196c3671u, 0x6e6b06e7u,
        0xfed41b76u, 0x89d32be0u, 0x10da7a5au, 0x67dd4accu,
        0xf9b9df6fu, 0x8ebeeff9u, 0x17b7be43u, 0x60b08ed5u,
        0xd6d6a3e8u, 0xa1d1937eu, 0x38d8c2c4u, 0x4fdff252u,
        0xd1bb67f1u, 0xa6bc5767u, 0x3fb506ddu, 0x48b2364bu,
        0xd80d2bdau, 0xaf0a1b4cu, 0x36034af6u, 0x41047a60u,
        0xdf60efc3u, 0xa867df55u, 0x316e8eefu, 0x4669be79u,
        0xcb61b38cu, 0xbc66831au, 0x256fd2a0u, 0x5268e236u,
        0xcc0c7795u, 0xbb0b4703u, 0x220216b9u, 0x5505262fu,
        0xc5ba3bbeu, 0xb2bd0b28u, 0x2bb45a92u, 0x5cb36a04u,
        0xc2d7ffa7u, 0xb5d0cf31u, 0x2cd99e8bu, 0x5bdeae1du,
        0x9b64c2b0u, 0xec63f226u, 0x756aa39cu, 0x026d930au,
        0x9c0906a9u, 0xeb0e363fu, 0x72076785u, 0x05005713u,
        0x95bf4a82u, 0xe2b87a14u, 0x7bb12baeu, 0x0cb61b38u,
        0x92d28e9bu, 0xe5d5be0du, 0x7cdcefb7u, 0x0bdbdf21u,
        0x86d3d2d4u, 0xf1d4e242u, 0x68ddb3f8u, 0x1fda836eu,
        0x81be16cdu, 0xf6b9265bu, 0x6fb077e1u, 0x18b74777u,
        0x88085ae6u, 0xff0f6a70u, 0x66063bcau, 0x11010b5cu,
        0x8f659effu, 0xf862ae69u, 0x616bffd3u, 0x166ccf45u,
        0xa00ae278u, 0xd70dd2eeu, 0x4e048354u, 0x3903b3c2u,
        0xa7672661u, 0xd06016f7u, 0x4969474du, 0x3e6e77dbu,
        0xaed16a4au, 0xd9d65adcu, 0x40df0b66u, 0x37d83bf0u,
        0xa9bcae53u, 0xdebb9ec5u, 0x47b2cf7fu, 0x30b5ffe9u,
        0xbdbdf21cu, 0xcabac28au, 0x53b39330u, 0x24b4a3a6u,
        0xbad03605u, 0xcdd70693u, 0x54de5729u, 0x23d967bfu,
        0xb3667a2eu, 0xc4614ab8u, 0x5d681b02u, 0x2a6f2b94u,
        0xb40bbe37u, 0xc30c8ea1u, 0x5a05df1bu, 0x2d02ef8du
    };
    uint32_t i;
    uint8_t* pData = (uint8_t *)data;
    
    for (i = 0u; i < dataLen; i++){
        fcs = (fcs >> 8u) ^ fcs_table[(fcs ^ pData[i]) & 0xffu];
    }
    return (fcs ^ 0xffffffff);
}

/***********************************************************
CRC16 Coding & Decoding G(X) = X^16+X^12+X^5+1
***********************************************************/
static uint16_t trdpCRC16 (const void *ptr, uint32_t len, uint16_t crc_init){
    const uint16_t crc16_table[256]={
        0x0000,0x1021,0x2042,0x3063,0x4084,0x50A5,0x60C6,0x70E7,
        0x8108,0x9129,0xA14A,0xB16B,0xC18C,0xD1AD,0xE1CE,0xF1EF,
        0x1231,0x0210,0x3273,0x2252,0x52B5,0x4294,0x72F7,0x62D6,
        0x9339,0x8318,0xB37B,0xA35A,0xD3BD,0xC39C,0xF3FF,0xE3DE,
        0x2462,0x3443,0x0420,0x1401,0x64E6,0x74C7,0x44A4,0x5485,
        0xA56A,0xB54B,0x8528,0x9509,0xE5EE,0xF5CF,0xC5AC,0xD58D,
        0x3653,0x2672,0x1611,0x0630,0x76D7,0x66F6,0x5695,0x46B4,
        0xB75B,0xA77A,0x9719,0x8738,0xF7DF,0xE7FE,0xD79D,0xC7BC,
        0x48C4,0x58E5,0x6886,0x78A7,0x0840,0x1861,0x2802,0x3823,
        0xC9CC,0xD9ED,0xE98E,0xF9AF,0x8948,0x9969,0xA90A,0xB92B,
        0x5AF5,0x4AD4,0x7AB7,0x6A96,0x1A71,0x0A50,0x3A33,0x2A12,
        0xDBFD,0xCBDC,0xFBBF,0xEB9E,0x9B79,0x8B58,0xBB3B,0xAB1A,
        0x6CA6,0x7C87,0x4CE4,0x5CC5,0x2C22,0x3C03,0x0C60,0x1C41,
        0xEDAE,0xFD8F,0xCDEC,0xDDCD,0xAD2A,0xBD0B,0x8D68,0x9D49,
        0x7E97,0x6EB6,0x5ED5,0x4EF4,0x3E13,0x2E32,0x1E51,0x0E70,
        0xFF9F,0xEFBE,0xDFDD,0xCFFC,0xBF1B,0xAF3A,0x9F59,0x8F78,
        0x9188,0x81A9,0xB1CA,0xA1EB,0xD10C,0xC12D,0xF14E,0xE16F,
        0x1080,0x00A1,0x30C2,0x20E3,0x5004,0x4025,0x7046,0x6067,
        0x83B9,0x9398,0xA3FB,0xB3DA,0xC33D,0xD31C,0xE37F,0xF35E,
        0x02B1,0x1290,0x22F3,0x32D2,0x4235,0x5214,0x6277,0x7256,
        0xB5EA,0xA5CB,0x95A8,0x8589,0xF56E,0xE54F,0xD52C,0xC50D,
        0x34E2,0x24C3,0x14A0,0x0481,0x7466,0x6447,0x5424,0x4405,
        0xA7DB,0xB7FA,0x8799,0x97B8,0xE75F,0xF77E,0xC71D,0xD73C,
        0x26D3,0x36F2,0x0691,0x16B0,0x6657,0x7676,0x4615,0x5634,
        0xD94C,0xC96D,0xF90E,0xE92F,0x99C8,0x89E9,0xB98A,0xA9AB,
        0x5844,0x4865,0x7806,0x6827,0x18C0,0x08E1,0x3882,0x28A3,
        0xCB7D,0xDB5C,0xEB3F,0xFB1E,0x8BF9,0x9BD8,0xABBB,0xBB9A,
        0x4A75,0x5A54,0x6A37,0x7A16,0x0AF1,0x1AD0,0x2AB3,0x3A92,
        0xFD2E,0xED0F,0xDD6C,0xCD4D,0xBDAA,0xAD8B,0x9DE8,0x8DC9,
        0x7C26,0x6C07,0x5C64,0x4C45,0x3CA2,0x2C83,0x1CE0,0x0CC1,
        0xEF1F,0xFF3E,0xCF5D,0xDF7C,0xAF9B,0xBFBA,0x8FD9,0x9FF8,
        0x6E17,0x7E36,0x4E55,0x5E74,0x2E93,0x3EB2,0x0ED1,0x1EF0
    };
    uint16_t crc = 0,oldcrc16 = 0;
    uint8_t  temp;
    uint8_t* pData = (uint8_t *)ptr;
	
    crc = crc_init;
    while (len--!=0){
        temp = (crc>>8)&0xff;
        oldcrc16 = crc16_table[(*pData) ^ temp];
        crc= (crc<<8) ^ oldcrc16;
        pData++;
    }
 
    return(crc);
}


//crc16Encode(0,0x1021,0,1,1,puchMsg,usDataLen)
uint16_t crc16Encode(uint16_t wCRCin,uint16_t wCPoly,uint16_t wResultXOR,uint8_t input_invert,uint8_t ouput_invert,const void *pData,uint32_t usDataLen)
{
    uint8_t wChar = 0;
	uint8_t* puchMsg = (uint8_t *)pData;
	uint32_t i = 0;
	
    while (usDataLen--){
        wChar = *(puchMsg++);
		//输入值反转
        if(0x00 != input_invert){
            uint8_t temp_char = wChar;
            wChar=0;
            for(i=0;i<8;++i){
                if(temp_char&0x01)
                    wChar|=0x01<<(7-i);
                temp_char>>=1;
            }
        }
		
        wCRCin ^= (wChar << 8);
        for (i = 0; i < 8; i++){
            if (wCRCin & 0x8000){
                wCRCin = (wCRCin << 1) ^ wCPoly;
            }else{
                wCRCin = wCRCin << 1;
			}
        }
    }
	
    if(0x00 != ouput_invert){
        uint16_t temp_short = wCRCin;
		
        wCRCin=0;
        for(i=0;i<16;++i){
            if(temp_short&0x01){
                wCRCin|=0x01<<(15-i);
			}
            temp_short>>=1;
        }
    }
	
    return (wCRCin^wResultXOR);
}




