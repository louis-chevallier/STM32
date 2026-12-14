
start :
	make clean  -C ../..
	-make  all  -C ../..
	echo compile done
	which STM32_Programmer_CLI
	STM32_Programmer_CLI -q -vb 2 -c port=SWD freq=160 -w ../../build/beam02.elf
#	STM32_Programmer_CLI -q -vb 2 -c port=SWD -swv freq=4000 portnumber=0 -RA 	
	STM32_Programmer_CLI -q -vb 2 -c port=SWD  -swv freq=160 portnumber=all -RA 


start1 :
	make clean  -C ../../Release
	-make  all  -C ../../Release
	echo compile done

	which STM32_Programmer_CLI
	STM32_Programmer_CLI -q -vb 2 -c port=SWD freq=160 -w ../../Release/beam02.elf
#	STM32_Programmer_CLI -q -vb 2 -c port=SWD -swv freq=4000 portnumber=0 -RA 	
	STM32_Programmer_CLI -q -vb 2 -c port=SWD  -swv freq=160 portnumber=all -RA 

