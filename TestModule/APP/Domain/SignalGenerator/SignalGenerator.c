/*
 * SignalGenerator.c
 *
 *  Created on: 14 abr 2026
 *      Author: Christogarm
 */

#include "SignalGenerator.h"
#include <stddef.h>

/* Prototipos de las funciones privadas */
static SG_STATUS SG_getBuffer(signalGenerator_t * sg_);
static SG_STATUS SG_getBufferStep(signalGenerator_t * sg_);
static SG_STATUS SG_getBufferRamp(signalGenerator_t * sg_);
static SG_STATUS SG_getBufferSinusoidal(signalGenerator_t * sg_);
static float SG_Pow(float value_, uint16_t index_);


/* Funciones Publicas */

SG_STATUS SG_Init(signalGenerator_t * sg_, void ** buffers_, uint16_t sizeBuffer_, SG_CONFIG config, FunctionSensor_t functionSensor_){

	/* Verifica si todos los apuntadores tenga direcciones validas */
	if (sg_ == NULL || buffers_[0] == NULL || buffers_[1] == NULL || functionSensor_ == NULL)
		return SG_STATUS_NULL_POINTER;

	/* Verificacion del tamanio del Buffer */
	if(sizeBuffer_ < 1)
		return SG_STATUS_ERROR;

	sg_ ->sizeBuffer = sizeBuffer_;

	sg_->pointBufferIn = (float *) buffers_[0];
	sg_->pointBufferOut = (uint16_t *) buffers_[1];

	sg_->functionSensor = functionSensor_;

	sg_->config = config;

	/* Seleccionamos el tipo de Funcion de Salida del  */
	switch (sg_->config) {
		case SG_CONFIG_BUFFER:
			if(SG_getBuffer(sg_) != SG_STATUS_OK)
				return SG_STATUS_ERROR;
			break;

		case SG_CONFIG_STEP:
			if(SG_getBufferStep(sg_) != SG_STATUS_OK)
				return SG_STATUS_ERROR;
			break;

		case SG_CONFIG_RAMP:
			if(SG_getBufferRamp(sg_) != SG_STATUS_OK)
				return SG_STATUS_ERROR;
			break;

		case SG_CONFIG_SINUSOIDAL:
			if(SG_getBufferSinusoidal(sg_) != SG_STATUS_OK)
				return SG_STATUS_ERROR;
			break;
		default:
			return SG_STATUS_ERROR;
			break;
	}

	SG_Reset(sg_);			// Borramos el indice del buffer
	sg_ -> ready = 1;


	return SG_STATUS_OK;
}

SG_STATUS SG_Deinit(signalGenerator_t * sg_){
	if (sg_ == NULL)
		return SG_STATUS_NULL_POINTER;

	sg_ -> sizeBuffer = 0;
	sg_ -> indexBuffer = 0;
	sg_ -> outSignal = 0;

	sg_ -> pointBufferIn = NULL;
	sg_ -> pointBufferOut = NULL;
	sg_ -> config = SG_CONFIG_NULL;

	sg_->functionSensor = NULL;

	sg_-> ready = 0;
	return SG_STATUS_OK;
}

SG_STATUS SG_Update(signalGenerator_t * sg_){
	if (sg_ == NULL || sg_ ->pointBufferOut == NULL )
		return SG_STATUS_NULL_POINTER;
	if (!(sg_ -> ready))
		return SG_STATUS_ERROR;

	sg_->indexBuffer++;

	if(sg_->indexBuffer >= sg_->sizeBuffer)
		sg_->indexBuffer = 0;

	sg_->outSignal = sg_->pointBufferOut[sg_->indexBuffer];

	return SG_STATUS_OK;
}


SG_STATUS SG_Reset(signalGenerator_t * sg_){	// Reinicia el Indice del Buffer
	if (sg_ == NULL)
		return SG_STATUS_NULL_POINTER;
	if (sg_ ->sizeBuffer < 1)
		return SG_STATUS_ERROR;


	sg_ -> indexBuffer = 0xFFFF;
	sg_ -> outSignal = sg_ ->pointBufferOut[0];

	return SG_STATUS_OK;
}


/* Funciones Privadas */

static SG_STATUS SG_getBuffer(signalGenerator_t * sg_){
	float dacValue = 0;
	for (uint16_t var = 0; var < sg_->sizeBuffer; var++) {
		dacValue = gainDAC * sg_->functionSensor(sg_->pointBufferIn[var]);;

		if(dacValue < 0 || dacValue > ((1 << nBitsDAC) - 1) )
			return SG_STATUS_ERROR;

		sg_->pointBufferOut[var] = (uint16_t) dacValue;
	}
	return SG_STATUS_OK;
}

static SG_STATUS SG_getBufferStep(signalGenerator_t * sg_){
	float dacValue = 0;
	for (uint16_t var = 0; var < 2; var++) {
		dacValue = gainDAC * sg_->functionSensor(sg_->pointBufferIn[var]);

		if(dacValue < 0 || dacValue > ((1 << nBitsDAC) - 1) )
			return SG_STATUS_ERROR;

		sg_->pointBufferOut[var] = (uint16_t) dacValue;
	}

	return SG_STATUS_OK;
}

static SG_STATUS SG_getBufferRamp(signalGenerator_t * sg_){

	float dacValueMax = gainDAC * sg_->functionSensor(sg_->pointBufferIn[0]);;
	float dacValueMin = gainDAC * sg_->functionSensor(sg_->pointBufferIn[1]);;

	if(dacValueMax < 0 || dacValueMax > ((1 << nBitsDAC) - 1))
		return SG_STATUS_ERROR;
	if(dacValueMin < 0 || dacValueMin > ((1 << nBitsDAC) - 1))
		return SG_STATUS_ERROR;
	if(dacValueMin > dacValueMax)
		return SG_STATUS_ERROR;

	float dacDelta = (dacValueMax - dacValueMin)/sg_->sizeBuffer;
	float dacIncrease = dacValueMin;

	for (uint16_t var = 0; var < sg_->sizeBuffer; var++) {
		sg_->pointBufferOut[var] = (uint16_t) dacIncrease;
		dacIncrease += dacDelta;
	}

	return SG_STATUS_OK;
}

static SG_STATUS SG_getBufferSinusoidal(signalGenerator_t * sg_){

	float dacValueAmp = gainDAC * sg_->functionSensor(sg_->pointBufferIn[0]);;

	if(dacValueAmp < 0 || dacValueAmp > ((1 << nBitsDAC) - 1))
		return SG_STATUS_ERROR;

	float dacOffset = ((1 << nBitsDAC) - 1) / 2.0f;

	 if (dacValueAmp > dacOffset)
		 return SG_STATUS_ERROR;

	 float twoPi    = 6.28318530f;
	 float angleStep = twoPi / (float) sg_->sizeBuffer;

	 for (uint16_t var = 0; var < sg_->sizeBuffer; var++) {

		 /* Angulo actual en [-PI, PI] para mejor precision de Taylor */
		 float angle = angleStep * var;

		 /* Normalizar a [-PI, PI] */
		 if (angle > 3.14159265f)
			 angle -= twoPi;

		 /* Serie de Taylor: sin(x) = x - x^3/6 + x^5/120 - x^7/5040 + x^9/362880 */
		 float sinVal = SG_Pow(angle, 1) / 1.0f
				 	 	 - SG_Pow(angle, 3) / 6.0f
	                     + SG_Pow(angle, 5) / 120.0f
	                     - SG_Pow(angle, 7) / 5040.0f
	                     + SG_Pow(angle, 9) / 362880.0f;

		 /* Escalar al rango DAC: offset + amplitud * sin */
		 float dacValue = dacOffset + dacValueAmp * sinVal;

		 /* Clamp por seguridad ante errores de redondeo */
		 if (dacValue < 0)
			 dacValue = 0;
		 if (dacValue > ((1 << nBitsDAC) - 1))
			 dacValue = (float)((1 << nBitsDAC) - 1);

		 sg_->pointBufferOut[var] = (uint16_t) dacValue;
	 }

	return SG_STATUS_OK;
}

static float SG_Pow(float value_, uint16_t index_){
	float resul = 1;
	for (uint16_t var = 0; var < index_; ++var) {
		resul *= value_;
	}
	return resul;
}


