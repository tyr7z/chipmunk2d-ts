/** Removes obj by moving the last element into its slot (cpArrayDeleteObj). Order is not preserved. */
export function arrayDeleteObj<T>(arr: T[], obj: T): void {
	const i = arr.indexOf(obj);
	if (i < 0) return;

	const last = arr.pop() as T;
	if (i < arr.length) arr[i] = last;
}
