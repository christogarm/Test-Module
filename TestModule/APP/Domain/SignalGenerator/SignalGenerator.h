/*
 * SignalGenerator.h
 *
 *  Created on: 14 abr 2026
 *      Author: chris
 */

#ifndef DOMAIN_SIGNALGENERATOR_SIGNALGENERATOR_H_
#define DOMAIN_SIGNALGENERATOR_SIGNALGENERATOR_H_

#include <stdint.h>


/* Relacion entre el valor de un sensor a un valor de un DAC de 12 Bits */
#define nBitsDAC										12
#define VREF_DAC										3.3

/* Estas macros no deben ser modificadas, son para aplicarlas en las funciones */
#define gainDAC											(((1 << nBitsDAC) - 1) / VREF_DAC)

/* Funcion para la conversion entre los valores del sensor a un valor para el DAC */
typedef float (*FunctionSensor_t)(float sensorValue_);

/* Estado de las funciones  */
typedef enum{
	SG_STATUS_OK,
	SG_STATUS_ERROR,
	SG_STATUS_NULL_POINTER
}SG_STATUS;

/* Tipo de Configuracion */
typedef enum{
	SG_CONFIG_NULL,
	SG_CONFIG_BUFFER,					// Configuracion de un buffer personalizado
	SG_CONFIG_STEP,						// Configuracion de un Escalon
	SG_CONFIG_RAMP,						// Configuracion de una senial Rampa
	SG_CONFIG_SINUSOIDAL				// Configuracion de una senial senoidal
}SG_CONFIG;

/* Estructura de Datos que almacenara la funcion de Salida */
typedef struct{
	float * pointBufferIn;				// Buffer de Entrada, tendra los valores de los sensores
	uint16_t * pointBufferOut;				// Buffer de Salida, tendra los valores del DAC

	uint16_t sizeBuffer;				// Tamanio de los Buffers
	uint16_t indexBuffer;				// Indice del arreglo de los buffers

	uint16_t outSignal;					// Salida para el DAC

	SG_CONFIG config;					// Configuracion del tipo senial

	_Bool ready;						// Esta estructura esta lista para usarse

	FunctionSensor_t functionSensor;	// Funcion del Sensor para la conversion del valor de un sensor a DAC
}signalGenerator_t;


/* Prototipos de las Funciones */
SG_STATUS SG_Init(signalGenerator_t * sg_, void ** buffers_, uint16_t sizeBuffer_, SG_CONFIG config_, FunctionSensor_t functionSensor_);					// Inicializacion del estructura del generador de seniales
SG_STATUS SG_Deinit(signalGenerator_t * sg_);																			// Desinilizacion de la Estructura
SG_STATUS SG_Update(signalGenerator_t * sg_);																			// Da un nuevo valor de Salida
SG_STATUS SG_Reset(signalGenerator_t * sg_);																			// Reinicia el Indice del Buffer


#endif /* DOMAIN_SIGNALGENERATOR_SIGNALGENERATOR_H_ */
